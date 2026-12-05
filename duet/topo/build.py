"""From the optimised field to a printable part, and the checks that judge it.

Surface: the filtered field x_tilde is smooth by construction (it is a cone-filtered density), so its eta_n
iso-surface IS the blueprint boundary, and near a drawn body the filter has already blended the member into the body
(a fillet whose radius is the filter radius). It is sampled with cubic interpolation at a fine pitch, held
`clip_margin` inside every keep-out (except where it meets a drawn body), meshed by marching cubes and lightly Taubin
smoothed. Then, exactly: (generated + drawn) intersect envelope minus cuts. Mounting features stay exact. Then the export cleanup
(export_cleanup): voxel specks under 1 mm3 and surface slivers under the 2.0 wall floor with under 10 mm3 of core are
taken off the exact part, drawn bodies and every member over 2.0 untouched; result.json lists what went (export_cleanup).
Then export_mesh: the exact part welded at STL (float32) precision (pinches left unwelded), collapsed faces and open specks dropped,
checked watertight and against the exact volume; a failed export is a FAIL result.json with its reason.

Checks: nox/solid_check.py (the hard gate, unchanged), function check (drawn complete, nothing in cuts or keep-outs),
as-built strength (voxel FE of the built part, every real load case, layer-aware failure indices), mass.
"""
import os
import json
import time
import importlib.util
import numpy as np
from scipy import ndimage as ndi

from .part import tm, man, voxelise
from .material import allowables
from .fem import Solver
from .audit import MemoryRefused

HERE = os.path.dirname(os.path.abspath(__file__))


# ------------------------------------------------------------------------------------------------------ surface
def surface(layout, pitch=None, clip_margin=0.5, max_points=60e6, taubin_iters=8, log=print):
    import trimesh
    from skimage import measure
    part = layout.part
    h = part.h
    shape = part.shape
    eta_n = layout.s.eta[1]
    xt = layout.result["xt"].reshape(shape)
    up = max(2, int(round(h / (pitch or 0.3))))
    while np.prod(np.array(shape) * up) > max_points and up > 2:
        up -= 1
    p = h / up
    t0 = time.time()
    xf = ndi.zoom(xt, up, order=3, mode="grid-constant", cval=0.0, grid_mode=True)
    o = np.asarray(part.origin)
    axes = [o[k] + (np.arange(xf.shape[k]) + 0.5) * p for k in range(3)]
    if layout.s.finish == "organic":
        return _organic_surface(layout, xf, axes, p, up, clip_margin, t0, log)
    f = (xf - eta_n) / max(1e-9, 1.0 - eta_n)                              # > 0 inside, ~ 1 per filter radius
    del xf
    # keep-out margin: generated material stays clip_margin inside env - cuts, except near drawn bodies
    allowed = part.env_m - part.cuts_m
    A = voxelise(tm(allowed), *axes)
    din = ndi.distance_transform_edt(A) * p
    D = voxelise(part.drawn_t, *axes)
    near_drawn = ndi.distance_transform_edt(~D) * p <= 2.0 * clip_margin + p
    g = np.where(near_drawn, din, din - clip_margin) / layout.R_mm           # same scale as f
    del din, near_drawn
    F = np.minimum(f, g)
    F[~A] = np.minimum(F[~A], -0.05)
    F = np.pad(F, 1, constant_values=-1.0)
    F[np.abs(F) < 1e-4] = -1e-4                                           # exact zeros make degenerate MC faces
    gen_vox = float((F > 0).sum()) * p ** 3
    v, fc, _, _ = measure.marching_cubes(F.astype(np.float32), 0.0, spacing=(p, p, p))
    v += o - p / 2.0 + np.array([1.1e-4, 0.7e-4, 0.9e-4])                  # pad offset (+0.5 p cell centre - 1 p pad)
    mesh = trimesh.Trimesh(v, fc, process=True)
    if mesh.volume < 0:
        mesh.invert()
    if taubin_iters:
        trimesh.smoothing.filter_taubin(mesh, lamb=0.5, nu=0.53, iterations=taubin_iters)
    log(f"build: surface at pitch {p:.3f} mm (x{up}), generated field {gen_vox / 1000:.2f} cm3, mesh "
        f"{len(mesh.faces):,} faces, {time.time() - t0:.0f} s")
    return mesh


def _sdf(M, p):
    """signed distance in mm of a voxel mask, positive outside."""
    return ((ndi.distance_transform_edt(~M) - ndi.distance_transform_edt(M)) * p).astype(np.float32)


def _smin(a, b, k):
    """polynomial smooth minimum (union of two signed distances with a blend of width k mm)."""
    if k <= 0:
        return np.minimum(a, b)
    hh = np.clip(0.5 + 0.5 * (b - a) / k, 0.0, 1.0)
    return b * (1.0 - hh) + a * hh - k * hh * (1.0 - hh)


def skin_field(part, axes, p, skin_mm):
    """the functional skins at the fine pitch, from the exact bodies (same rule as Part.functional_skin): drawn voxels
    (minus cuts) within skin_mm of a cut or of the outside of the envelope as given, plus drawn voxels outside it, plus
    every drawn body that touches neither."""
    D = voxelise(part.drawn_t, *axes)
    C = voxelise(part.cuts_t, *axes)
    O = ~voxelise(part.env0_t, *axes)
    D &= ~C
    d = (ndi.distance_transform_edt(~(C | O)) - 0.5) * p
    K = D & ((d <= skin_mm) | O)
    lab, n = ndi.label(D, np.ones((3, 3, 3), bool))
    if n:
        has = np.asarray(ndi.maximum(K, lab, np.arange(1, n + 1)), bool)
        K |= np.r_[False, ~has][lab] & D
        # the bodies the main support holds stay whole (Part.held_bodies): a fine body is held where it meets one
        o = np.asarray(part.origin)
        ijk = [np.clip(np.floor((np.asarray(axes[k]) - o[k]) / part.h).astype(int), 0, part.shape[k] - 1)
               for k in range(3)]
        Hc = part.held_bodies().reshape(part.shape)[np.ix_(*ijk)]
        held = np.unique(lab[Hc & D])
        K |= np.isin(lab, held[held > 0]) & D
    return K, C, O


try:                                                     # DUET COPY: scikit-fmm may be missing (nothing is installed tonight)
    import skfmm as _skfmm
    FMM_PATH = "skfmm"
except ImportError:
    _skfmm = None
    FMM_PATH = "scipy_edt_fallback"


def _fmm_scipy(phi, p, band):
    """DEFAULT (Duet copy, 3 Dec, used only when `import skfmm` fails): signed distance in mm, positive where phi > 0, from
    scipy.ndimage Euclidean distance transforms on the same narrow band. Far from the zero level: the EDT of the inside / outside
    masks, less half a voxel (the face between the last inside and first outside sample). Within 1.5 voxels of the zero level: the
    first-order subcell estimate phi / |grad phi| (what fast marching initialises its front with), so planes and curves keep their
    subvoxel position instead of the mask's voxel steps. The two agree to a fraction of a voxel at the seam; the caller's Gaussian
    and Taubin passes are unchanged."""
    phi = np.asarray(phi, np.float64)
    M = phi > 0
    din = ndi.distance_transform_edt(M) * p
    dout = ndi.distance_transform_edt(~M) * p
    d = np.where(M, din - 0.5 * p, -(dout - 0.5 * p))
    g = np.gradient(phi, p)
    gn = np.sqrt(g[0] ** 2 + g[1] ** 2 + g[2] ** 2)
    del g
    with np.errstate(divide="ignore", invalid="ignore"):
        loc = phi / gn
    near = (np.abs(d) <= 1.5 * p) & np.isfinite(loc) & (gn > 1e-9) & (np.abs(loc) <= 1.5 * p)
    d[near] = loc[near]
    return np.clip(d, -band, band).astype(np.float32)


def _fmm(phi, p, band):
    """signed distance in mm, positive where phi > 0, from a continuous field (the zero level is found to subcell
    accuracy, so planes and curves come out without voxel steps); computed in a narrow band, +-band outside it."""
    phi = np.asarray(phi, np.float64)
    if phi.min() >= 0 or phi.max() <= 0:
        return np.full(phi.shape, band if phi.max() > 0 else -band, np.float32)
    if _skfmm is None:
        return _fmm_scipy(phi, p, band)
    skfmm = _skfmm
    d = skfmm.distance(phi, dx=p, narrow=band)
    if np.ma.isMaskedArray(d):
        d = np.where(d.mask, np.where(phi > 0, band, -band), d.data)
    return np.clip(d, -band, band).astype(np.float32)


def _mask_dist(M, p, band):
    """signed distance in mm of a voxel mask, positive inside: the mask is blurred by one voxel and its 0.5 level
    redistanced, so a voxelised plane or cylinder comes back flat or round instead of terraced."""
    return _fmm(ndi.gaussian_filter(M.astype(np.float32), 1.0) - 0.5, p, band)


def _smax(a, b, k):
    return -_smin(-a, -b, k)


def _organic_surface(layout, xf, axes, p, up, clip_margin, t0, log, taubin_iters=6):
    """one smooth field: the generated region (eta_n level set of the filtered field, redistanced from the continuous
    field, held clip_margin inside env - cuts with a rounded fillet) smooth-unioned with the functional skins
    (fillet_mm), the skins' free rims rounded by skin_round_mm (a morphological opening); the skins run 1 mm into the
    cuts and past the envelope so the exact booleans in assemble() cut the holes and contact faces flat and true."""
    import trimesh
    from skimage import measure
    part, s = layout.part, layout.s
    eta_n = s.eta[1]
    band = 2.0 * max(s.fillet_mm, s.skin_round_mm, clip_margin) + 4.0 * p + 2.0
    d_gen = -_fmm(xf - eta_n, p, band)                                     # > 0 outside the generated material
    del xf
    sm = getattr(s, "smooth_cells", 0.0) * part.h
    if sm > 0:
        # v2 (Dec 2026): smooth the generated part's distance field before the iso-surface, so the skin has no grid-cell
        # lumps or dimples. A Gaussian of a signed distance is a short mean-curvature flow: it irons out wobble one cell
        # wide and leaves members, fillets and joints, which bend over many cells, nearly where they were; the volume
        # bisection below puts back what it shrinks (Swierstra et al. 2020 SMO 62:1009; Vogiatzis et al. 2018; Liu et al.
        # 2018 SMO 57:2457). Tested on 5 benchmarks: same stiffness, bump height (topo/surface_quality.py) up to 34 % lower.
        d_gen = ndi.gaussian_filter(d_gen, sm / p, mode="nearest")
    A = voxelise(tm(part.env_m - part.cuts_m), *axes)
    d_off = clip_margin - _mask_dist(A, p, band)                          # > 0 within clip_margin of a keep-out
    K, C, O = skin_field(part, axes, p, s.skin_mm)
    Kx = K | ((C | O) & (ndi.distance_transform_edt(~K) * p <= 1.0))
    r = s.skin_round_mm
    # the part of the skin the function check holds to: all of it but the free rim that the rounding may take
    Kc = K & (ndi.distance_transform_edt(K | C | O) * p > r + p) if r > 0 else K
    del C, O
    d_skin = -_mask_dist(Kx, p, band)
    del Kx
    if r > 0:                                                             # opening: round the skins' free convex rims
        d_skin = -_fmm(-(d_skin + r), p, band) - r
    # the build keeps the layout's volume: one level offset t (mm) of the generated field before it is held off the
    # keep-outs (edge rounded, not creased), so the clip, the rounding and the fillets neither thin nor fatten the
    # optimised design (organic-v2: -6 % without it)
    target = float(layout.result["rho_n"].sum()) * part.h ** 3
    field = lambda t: _smin(_smax(d_gen - t, d_off, 2.0 * clip_margin), d_skin, s.fillet_mm)
    vol = lambda t: float(((field(t) < 0) & A).sum()) * p ** 3
    lo_t, hi_t = -1.0, 1.5
    if vol(lo_t) > target:
        t = lo_t
    elif vol(hi_t) < target:
        t = hi_t
    else:
        for _ in range(18):
            t = 0.5 * (lo_t + hi_t)
            lo_t, hi_t = (t, hi_t) if vol(t) < target else (lo_t, t)
        t = 0.5 * (lo_t + hi_t)
    d = field(t)
    vt = float(((d < 0) & A).sum()) * p ** 3
    del d_gen, d_skin, d_off, A
    F = np.pad(-d, 1, constant_values=-band)
    del d
    # samples exactly on the level give degenerate marching-cubes faces; Taubin then pulls spikes off them through
    # the keep-out margin and the exact cut leaves voxel slivers (holder organic-v2: 27 shells, 5 voxel bodies)
    F[np.abs(F) < 1e-4] = -1e-4
    gen_vox = float((F > 0).sum()) * p ** 3
    v, fc, _, _ = measure.marching_cubes(F.astype(np.float32), 0.0, spacing=(p, p, p))
    del F
    o = np.asarray(part.origin)
    v += o - p / 2.0 + np.array([1.1e-4, 0.7e-4, 0.9e-4])
    mesh = trimesh.Trimesh(v, fc, process=True)
    if mesh.volume < 0:
        mesh.invert()
    if taubin_iters:
        trimesh.smoothing.filter_taubin(mesh, lamb=0.5, nu=0.53, iterations=taubin_iters)
    layout._skin_fine = (Kc, axes, p)
    log(f"build: organic surface at pitch {p:.3f} mm (x{up}), skins {K.sum() * p ** 3 / 1000:.2f} cm3, field "
        f"{gen_vox / 1000:.2f} cm3, in env - cuts {vt / 1000:.2f} cm3 (layout {target / 1000:.2f}, level offset {t:+.3f} mm), "
        f"fillet {s.fillet_mm} mm, rims {r} mm, mesh {len(mesh.faces):,} faces, "
        f"{time.time() - t0:.0f} s")
    return mesh


def assemble(layout, gen_mesh, speck_mm3=20.0, log=print):
    """the part as one manifold: organic finish = smooth field ^ env - cuts (exact holes and contact faces); drawn
    finish = (generated + drawn) ^ env - cuts. Loose specks under speck_mm3 dropped and reported."""
    part = layout.part
    S = man(gen_mesh)
    if layout.s.finish == "organic":
        P = (S ^ part.env_m) - part.cuts_m
    else:
        P = ((S + part.drawn_m) ^ part.env_m) - part.cuts_m
    bodies = P.decompose()
    vols = sorted([b.volume() for b in bodies], reverse=True)
    dropped, cavities = [], []
    if len(bodies) > 1:
        keep = []
        for b in bodies:
            v = b.volume()
            if v < 0:
                # an inverted shell is a sealed cavity of a body (the nominal field enclosed a void: a hollow section). A printed
                # part has none (Spark 13 Nov, foot nodes v8: the slicer fills it with supports that rattle inside for good): the
                # optimiser keeps the nominal field free of them (Settings.no_cavity, topo/cavity.py) and what the build still
                # seals is filled here (the shell is dropped, the body is solid there); the gate refuses any left
                # (tools/solid_check.py sealed_voids, inner_shells).
                cavities.append(round(-v, 2))
            elif v < speck_mm3:
                dropped.append(round(v, 2))
            else:
                keep.append(b)
        if dropped or cavities:
            P = type(P).compose(keep) if len(keep) > 1 else keep[0]
        log(f"build: {len(bodies)} shells, volumes {[round(v_, 1) for v_ in vols[:6]]} mm3; dropped specks {dropped}; "
            f"sealed cavities filled {cavities} mm3")
    return P, dict(bodies_raw=len(bodies), dropped_specks_mm3=dropped, cavities_mm3=cavities,
                   bodies=len([b for b in P.decompose() if b.volume() > 0]))


def _mask_mesh(M, lo, pitch):
    """a closed mesh round a voxel mask (marching cubes at the half level, so the surface runs half a voxel outside the cells)"""
    import trimesh
    from skimage import measure
    F = np.pad(M.astype(np.float32), 1)
    v, f, _, _ = measure.marching_cubes(F, 0.5, spacing=(pitch, pitch, pitch))
    v += np.asarray(lo, float) - 0.5 * pitch
    m = trimesh.Trimesh(v, f, process=True)
    if m.volume < 0:
        m.invert()
    return m


def export_cleanup(P, part, log=print, pitch=0.25, erode_mm=0.9, core_mm3=10.0, min_mm3=1.0, max_mm3=100.0):
    """the part as printed, without the surface detail the solid gate would fail it for (29 Oct: the rear arm and the front arm
    root, both strong, failed on one sliver each of 1.1 / 1.4 mm and 4 / 7 mm3 of core; node 21 carried 14 voxel specks):
      * pieces under min_mm3 at the gate's pitch (voxel dust: a shell, a flap on an edge) are dropped;
      * surface slivers thinner than 2 x erode_mm (the 2.0 wall floor: the gate's opening) whose core is under core_mm3 are
        removed by that opening, i.e. the sliver's residue component is subtracted, so the body under it is left as the
        opening leaves it. A wall with core_mm3 or more of core is structure, not detail: it stays for the gate to judge.
    Every drawn body is left untouched (the subtraction excludes it) and so is every member over 2 x erode_mm: the opening
    does not reach into it (where a sliver stands on a member's edge, the edge loses the under-0.4 mm residue the opening
    takes there). A thin wall that is itself drawn material (over half its residue inside the drawn bodies: a collar wall at a
    resin groove) is reported under kept_walls with drawn=True, never as removed; the audit (topo/audit.py drawn_wall) refuses such
    a setup before the run. The thin-wall measure is the gate's own (tools/solid_check.py thin_walls). Returns (P, report)."""
    import trimesh
    SC = _solid_check_module()
    t0 = time.time()
    PT = tm(P)
    lo = PT.bounds[0] - 2 * pitch; hi = PT.bounds[1] + 2 * pitch
    shape = tuple(int(np.ceil((hi[k] - lo[k]) / pitch)) for k in range(3))
    V = SC.voxels(PT, pitch, lo, shape)
    del PT; _trim()                                            # the mesh and its ray tree are not held under the gate's transforms
    st = ndi.generate_binary_structure(3, 1)
    rep = dict(pitch=pitch, erode_mm=erode_mm, core_limit_mm3=core_mm3, specks_mm3=[], slivers=[], kept_walls=[], removed_mm3=0.0)
    rm = np.zeros(shape, bool)
    lab0, n0 = ndi.label(V, st)
    if n0 > 1:
        vol0 = np.bincount(lab0.ravel()) * pitch ** 3
        small = np.where(vol0 < min_mm3)[0]; small = small[small > 0]
        if len(small):
            rm |= np.isin(lab0, small)
            rep["specks_mm3"] = sorted([round(float(vol0[k]), 3) for k in small], reverse=True)[:20]
            rep["specks"] = int(len(small))
    R, labr, thin, _ = SC.thin_walls(V, pitch, erode_mm, lo)
    Dv = None
    for t in thin:
        if t["kind"] != "wall":
            continue
        row = dict(at=t["at"], thick_mm=t["thick_mm"], core_mm3=t["core_mm3"], mm3=t["mm3"])
        if t["core_mm3"] < core_mm3 and t["mm3"] <= max_mm3:
            # a thin wall that is drawn material (a collar wall at a resin groove, a chamfered rim) is the setup's, not surface detail:
            # the subtraction below excludes the drawn bodies, so it is reported as kept, not as removed (7 Nov: the Scout nodes listed
            # 2..10 such "slivers removed" and the gate failed the same spots)
            if Dv is None:
                D = part.drawn_m - part.cuts_m if getattr(part, "cuts_m", None) is not None else part.drawn_m
                Dv = SC.voxels(tm(D), pitch, lo, shape) if D.volume() > 0 else np.zeros(shape, bool)
            w = labr == t["label"]
            row["drawn_share"] = round(float(Dv[w].mean()), 2)
            if row["drawn_share"] > 0.5:
                rep["kept_walls"].append(dict(row, drawn=True))
                continue
            rm |= w
            rep["slivers"].append(row)
        else:
            rep["kept_walls"].append(row)
    if not rm.any():
        log(f"build: export cleanup: nothing to remove ({time.time() - t0:.0f} s)")
        return P, rep
    # grow the removal by one voxel into air and other residue only, never into the opened body, so no flap thinner than a
    # voxel is left standing
    rm = ndi.binary_dilation(rm, st) & (~V | R)
    blob = man(_mask_mesh(rm, lo, pitch)) - part.drawn_m
    v0 = P.volume()
    P2 = P - blob
    rep["removed_mm3"] = round(v0 - P2.volume(), 2)
    log(f"build: export cleanup: {len(rep['specks_mm3'])} speck(s) {rep['specks_mm3'][:6]} mm3, {len(rep['slivers'])} sliver(s) "
        f"{[(w['thick_mm'], w['core_mm3']) for w in rep['slivers']]} (thick, core mm3) removed, {rep['removed_mm3']} mm3 in all; "
        f"{len(rep['kept_walls'])} thin wall(s) kept for the gate (over {core_mm3} mm3 of core, or drawn: "
        f"{len([w for w in rep['kept_walls'] if w.get('drawn')])}); {time.time() - t0:.0f} s")
    return P2, rep


class _Posed:
    """a part's drawn and cut manifolds moved with the part (export_cleanup reads only these two)"""
    def __init__(self, part, f):
        self.drawn_m = f(part.drawn_m)
        self.cuts_m = f(part.cuts_m) if getattr(part, "cuts_m", None) is not None else None


def posed_cleanup(P, part, mode, log=print, rounds=4):
    """export_cleanup where the print file is read (duet scout pass 5, 3 Dec): the gate's voxel grid is anchored to the mesh's own
    bounds, so which surface voxels of a knife edge (the smooth surface meeting a cut at a shallow angle, 0.3 to 0.4 mm thick) read
    solid, and whether one stands alone, depends on where the file sits: the engine's file passed, the same file moved to the bed
    read 4 plain bodies, its x-mirror (the twin's print) 3 to 14 (node T2, B1: 1 and 2 voxel bodies). Here the cleanup runs on the
    part in the print pose (moved to z = 0) and, with "mirror" in mode, on that pose's x-mirror too, each removal taken back to the
    part, round after round until both read clean (at most rounds). Returns (P in the print pose, report with z_shift)."""
    z0 = float(P.bounding_box()[2])
    P = P.translate([0.0, 0.0, -z0])
    poses = [("bed", lambda m: m, lambda m: m)]
    if "mirror" in mode:
        poses.append(("mirror", lambda m: m.mirror([1.0, 0.0, 0.0]), lambda m: m.mirror([1.0, 0.0, 0.0])))
    bed_part = _Posed(part, lambda m: m.translate([0.0, 0.0, -z0]))
    first, removed, n = None, 0.0, 0
    for n in range(1, rounds + 1):
        changed = False
        for nm, f, finv in poses:
            Q, rep = export_cleanup(f(P), _Posed(bed_part, f), log=log)
            first = first or rep
            if rep.get("removed_mm3", 0.0) > 0.0:
                P = finv(Q); changed = True; removed += rep["removed_mm3"]
        if not changed:
            break
    log(f"build: posed cleanup ({mode}): {n} round(s), {round(removed, 3)} mm3 removed in all; the file is written {-z0:+.4f} mm in z")
    return P.translate([0.0, 0.0, z0]), dict(first or {}, posed=mode, rounds=n, removed_mm3=round(removed, 3), z_shift=-z0)


_CAP_H = 1e-5          # a face thinner than this (mm) is a cap: nothing printable is 1e-5 mm
SIMPLIFY_MM = 0.005    # manifold edge collapse under this when the first weld found slivers (export_mesh)


def _split_caps(V, F, height=None, rounds=12):
    """zero-area faces with three distinct vertices (caps: the middle vertex lies on the long edge) cannot just be dropped, that
    opens three edges. Each is removed by splitting the face across its long edge at the middle vertex, so the connectivity stays
    closed. Returns (F, n_split, n_left)."""
    import trimesh
    height = _CAP_H if height is None else height
    n_split = 0
    for _ in range(rounds):
        m = trimesh.Trimesh(V, F, process=False)
        bad = ~m.nondegenerate_faces(height=height)
        if not bad.any():
            return F, n_split, 0
        edge_face = {}
        for fi, (a, b, c) in enumerate(F):
            edge_face[(a, b)] = fi; edge_face[(b, c)] = fi; edge_face[(c, a)] = fi
        used, newF, drop = set(), [], set()
        for fi in np.where(bad)[0]:
            a, b, c = F[fi]
            P3 = V[[a, b, c]]
            L = np.array([np.linalg.norm(P3[1] - P3[2]), np.linalg.norm(P3[2] - P3[0]), np.linalg.norm(P3[0] - P3[1])])   # edge opposite each vertex
            mid = int(np.argmax(L))                                    # the vertex opposite the longest edge is the middle one
            a, b, c = [F[fi][(mid + k) % 3] for k in (1, 2, 0)]          # rotate so that b is the middle: edges a->b, b->c, c->a (long)
            nb = edge_face.get((a, c))                                 # the face across the long edge, holding a->c
            if nb is None or nb in used or nb in drop or bad[nb]:
                continue
            fa, fb, fc = F[nb]
            x = [v for v in (fa, fb, fc) if v not in (a, c)]
            if len(x) != 1:
                continue
            x = x[0]
            newF += [[a, b, x], [b, c, x]]                             # a->c in nb becomes a->b->c, same orientation
            used.add(nb); drop.add(fi); n_split += 1
        if not drop:
            break
        keep = np.ones(len(F), bool); keep[list(drop)] = False; keep[list(used)] = False
        F = np.vstack([F[keep], np.asarray(newF, F.dtype)])
    m = trimesh.Trimesh(V, F, process=False)
    return F, n_split, int((~m.nondegenerate_faces(height=height)).sum())


PINCH_NUDGE_MM = 1e-3   # an unwelded pinch vertex moves this far into its own surface (weld_mesh): 1 um, 10 x the weld


def _nm_vertices(F):
    """the vertices of the edges more than two faces share (non-manifold)"""
    e = np.sort(np.vstack([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]), axis=1)
    u, c = np.unique(e, axis=0, return_counts=True)
    return np.unique(u[c > 2])


def weld_mesh(v, f, min_mm3=1.0, weld_mm=1e-4, big_mm3=None):
    """a closed trimesh from raw vertices / faces at STL precision: the vertices are quantised to float32 (what an STL holds) and
    welded within weld_mm (nothing printable is that small; float32 resolves 1.5e-5 at 250 mm), so the connectivity is one every
    reader rebuilds from positions; the faces that collapse (repeated indices; pairs folded onto each other, the two sides of a
    sliver thinner than that) are dropped; the zero-area caps left are split away (_split_caps); shells that are not closed or
    under min_mm3 are dropped.
    A pinch (two surfaces of the part touching within weld_mm: a member grazing another, a fillet on a cut edge) welds into a
    non-manifold edge, and trimesh calls the whole shell not watertight: the weld then dropped the part's main body (10 Nov:
    scout_v4_frame, 95 cm3 of 95, the export kept 55 mm3 of specks and called itself watertight). The vertex clusters of such an
    edge are left unwelded (the raw mesh from manifold is closed, so its own connectivity holds there) and each of their vertices
    moves PINCH_NUDGE_MM into its own surface, so a reader welding the STL by position cannot join them again. An open shell over
    big_mm3 (default 10 x min_mm3) is never dropped: it stays, and the mesh is not watertight (a failed export, said so).
    Returns (mesh, report)."""
    import trimesh
    big_mm3 = 10.0 * min_mm3 if big_mm3 is None else big_mm3
    v32 = np.asarray(v, np.float64).astype(np.float32).astype(np.float64)
    f = np.asarray(f, np.int64)
    _, first, cl = np.unique(np.round(v32 / weld_mm).astype(np.int64), axis=0, return_index=True, return_inverse=True)
    cl = cl.ravel(); ncl = len(first)
    sep = np.zeros(ncl, bool)                                  # clusters left unwelded (pinches)
    for attempt in range(4):
        own = sep[cl]
        ids = np.where(own, ncl + np.arange(len(v32)), cl)     # an unwelded raw vertex keeps an id of its own
        V = np.zeros((ncl + len(v32), 3)); V[:ncl] = v32[first]
        if own.any():
            # each unwelded vertex moves PINCH_NUDGE_MM toward the centroid of its raw one-ring (into its own sheet, away from the other)
            ri = np.where(own)[0]
            fm = own[f].any(1); ff = f[fm]
            acc = np.zeros((len(v32), 3)); n = np.zeros(len(v32))
            for k in range(3):
                for j in (1, 2):
                    np.add.at(acc, ff[:, k], v32[ff[:, (k + j) % 3]]); np.add.at(n, ff[:, k], 1)
            d = acc[ri] / np.maximum(n[ri], 1)[:, None] - v32[ri]
            L = np.linalg.norm(d, axis=1)
            step = np.minimum(PINCH_NUDGE_MM, 0.25 * L) / np.maximum(L, 1e-30)
            V[ncl + ri] = (v32[ri] + d * step[:, None]).astype(np.float32).astype(np.float64)
        F = ids[f]
        rep = dict(faces_in=int(len(f)), degenerate=0, folded=0, caps_split=0, pinch_vertices=int(own.sum()))
        for _ in range(4):
            ok = (F[:, 0] != F[:, 1]) & (F[:, 1] != F[:, 2]) & (F[:, 0] != F[:, 2])
            rep["degenerate"] += int((~ok).sum())
            F = F[ok]
            key = np.sort(F, axis=1)
            _, inv, cnt = np.unique(key, axis=0, return_inverse=True, return_counts=True)
            fold = cnt[inv.ravel()] > 1                       # the same three vertices twice: a collapsed sliver, both sides go
            rep["folded"] += int(fold.sum())
            F = F[~fold]
            F, ns, left = _split_caps(V, F)
            rep["caps_split"] += ns
            if not (ns or fold.any() or (~ok).any()):
                break
        nm = _nm_vertices(F)
        nm = nm[nm < ncl]
        if not len(nm):
            break
        sep[nm] = True                                         # unweld these clusters and weld again
    rep["caps_left"] = int(left)
    m = trimesh.Trimesh(V, F, process=False)
    m.remove_unreferenced_vertices()
    shells = m.split(only_watertight=False)
    keep, dropped, open_kept = [], [], []
    for sh in shells:
        vol = abs(float(sh.volume))
        if sh.is_watertight and vol >= min_mm3:
            keep.append(sh)
        elif not sh.is_watertight and vol >= big_mm3:
            keep.append(sh); open_kept.append(dict(faces=int(len(sh.faces)), mm3=round(vol, 1)))   # never drop a body
        else:
            dropped.append(dict(faces=int(len(sh.faces)), mm3=round(vol, 3), closed=bool(sh.is_watertight)))
    m = trimesh.util.concatenate(keep) if keep else m
    trimesh.repair.fix_normals(m)
    e = m.edges_sorted
    _, cnt = np.unique(e, axis=0, return_counts=True)
    rep.update(dropped_shells=sorted(dropped, key=lambda d: -d["faces"])[:20], n_dropped_shells=len(dropped), bodies=len(keep),
               open_kept=open_kept, faces=int(len(m.faces)), boundary_edges=int((cnt == 1).sum()), nonmanifold_edges=int((cnt > 2).sum()),
               watertight=bool(m.is_watertight and len(keep) >= 1 and not open_kept))
    return m, rep


def weld_clean(v, f, min_mm3=1.0):
    """weld_mesh, and when that found slivers (degenerate, folded or cap faces), manifold's own edge collapse under SIMPLIFY_MM
    (nothing printable is 5 um) on the welded mesh and a second weld: a sliver-ridden part (coincident surfaces in the booleans)
    welds closed but keeps needle faces that a reader dropping degenerates, or the page's decimation, tears open (node 5's recut
    lost 20..27 % of its volume decimated); after the collapse it is clean: 0 caps, reload-stable, decimates to the same volume."""
    m, rep = weld_mesh(v, f, min_mm3=min_mm3)
    rep["simplified"] = False
    if rep["degenerate"] or rep["folded"] or rep["caps_split"] or rep["caps_left"] or not rep["watertight"]:
        first = {k: rep[k] for k in ("degenerate", "folded", "caps_split", "caps_left", "watertight", "faces", "n_dropped_shells")}
        first["dropped_shells"] = rep["dropped_shells"][:3]                  # what the first weld dropped stays visible in the log
        if rep["watertight"]:
            # trimesh's watertight counts edges, not their winding; manifold3d refuses a mesh with a mis-wound pair (NotManifold) and
            # hands back an EMPTY solid, so the collapse and second weld gave 0 faces from a closed 735,898-face first pass (9 Nov:
            # overseer_head_mount, 7334 s of solve lost at the export). The second pass is taken only when it is closed, not empty
            # and holds the first pass's volume; otherwise the first-pass mesh is the export and the reason is reported.
            M = man(m)
            status = str(M.status()).split(".")[-1]
            m2, rep2 = None, None
            if M.num_tri():
                mg = M.simplify(SIMPLIFY_MM).to_mesh64()
                m2, rep2 = weld_mesh(np.asarray(mg.vert_properties)[:, :3], np.asarray(mg.tri_verts), min_mm3=min_mm3)
            v1 = abs(float(m.volume))
            if rep2 is not None and rep2["watertight"] and rep2["faces"] and abs(abs(float(m2.volume)) - v1) <= 1e-3 * v1 + 1.0:
                m, rep = m2, rep2
                rep["simplified"] = True
            else:
                rep["simplified"] = False
                rep["simplify_fallback"] = dict(manifold_status=status, winding_consistent=bool(m.is_winding_consistent),
                                                faces=0 if rep2 is None else rep2["faces"],
                                                watertight=False if rep2 is None else rep2["watertight"],
                                                mm3=None if m2 is None else round(abs(float(m2.volume)), 1), first_mm3=round(v1, 1))
        rep["first_pass"] = first
    return m, rep


def export_report(rep, tag="build: export"):
    return (f"{tag}: {rep['faces_in']:,} -> {rep['faces']:,} faces, {rep['degenerate']} degenerate + {rep['folded']} folded faces dropped, "
            f"{rep['caps_split']} caps split ({rep['caps_left']} left), {rep['n_dropped_shells']} shell(s) dropped {rep['dropped_shells'][:4]}, "
            f"{rep['bodies']} body(ies), {'first pass ' + str(rep['first_pass']) + ', simplified ' + str(SIMPLIFY_MM) + ' mm, ' if rep.get('simplified') else ''}"
            f"{'simplify refused ' + str(rep['simplify_fallback']) + ', first pass kept, ' if rep.get('simplify_fallback') else ''}"
            f"{str(rep['pinch_vertices']) + ' pinch vertices unwelded, ' if rep.get('pinch_vertices') else ''}"
            f"{'open shell(s) kept ' + str(rep['open_kept'][:4]) + ', ' if rep.get('open_kept') else ''}"
            f"{'LOST ' + str(rep['lost_mm3']) + ' of ' + str(rep.get('exact_mm3')) + ' mm3, ' if rep.get('lost_mm3') else ''}"
            f"{'watertight' if rep['watertight'] else 'NOT WATERTIGHT: ' + str(rep['boundary_edges']) + ' open, ' + str(rep['nonmanifold_edges']) + ' non-manifold edges'}")


def fill_cavities(P):
    """(P with every sealed cavity filled, [their volumes mm3]): a body's inverted shell (decompose: negative volume) is dropped, so
    the body is solid there (Spark 13 Nov, foot nodes v8: a sealed void prints full of supports that never come out)"""
    bodies = P.decompose()
    if len(bodies) < 2:
        return P, []
    keep = [b for b in bodies if b.volume() >= 0]
    cav = [round(-b.volume(), 2) for b in bodies if b.volume() < 0]
    if not cav:
        return P, []
    return (type(P).compose(keep) if len(keep) > 1 else keep[0]), cav


def export_mesh(P, log=print, min_mm3=1.0):
    """the one export of a manifold part, for the run and for tools/recut.py: P -> float64 mesh -> weld_clean. The exact part
    from the booleans holds sliver triangles thinner than float32 wherever two surfaces nearly coincide (the organic surface
    meeting a cut face; a recut cutting the holes a mesh already has); the raw mesh is closed, but an STL carries only
    positions, so a reader welding them got non-manifold edges and degenerate faces, and dropping those opened seams (29 Oct:
    the recut of node 5, 467 open edges; the head mount CI export, 931; node 21, 126 stray 1..3-face shells; the page's
    decimation tore node 5 open). Here the welding happens before the gate and the file, and the result is checked.
    Returns (mesh, report); report["watertight"] False is a failed export (the caller fails the part)."""
    P, cav = fill_cavities(P)                                  # the run's assemble already filled; a recut's own cuts never seal one, but
    mg = P.to_mesh64()                                         # an older print mesh read back can hold one (13 Nov: nodes 3-5)
    m, rep = weld_clean(np.asarray(mg.vert_properties)[:, :3], np.asarray(mg.tri_verts), min_mm3=min_mm3)
    rep["volume_mm3"] = round(float(m.volume), 1); rep["exact_mm3"] = round(float(P.volume()), 1)
    if cav:
        rep["cavities_filled_mm3"] = cav
    # the export holds the body the build made, or it is a failed export (10 Nov: a closed 55 mm3 export of a 95 cm3 part passed
    # as watertight): over EXPORT_LOSS of the exact volume (and 5 mm3: dropped specks) gone is reported and fails the part
    lost = abs(rep["exact_mm3"]) - abs(rep["volume_mm3"])
    if lost > EXPORT_LOSS * abs(rep["exact_mm3"]) + 5.0:
        rep["lost_mm3"] = round(lost, 1)
        rep["watertight"] = False
    msg = export_report(rep)
    log(msg if rep["watertight"] else "ERROR " + msg)
    return m, rep


EXPORT_LOSS = 1e-3      # share of the exact volume the export may lose (specks under min_mm3) before it is a failed export


class ExportError(RuntimeError):
    pass


def require_mesh(PT, export, P=None):
    """an empty export is a failed build, said as such (9 Nov: an empty mesh reached the gate, which died on mesh.bounds None)"""
    if PT is None or len(PT.faces) == 0:
        raise ExportError(f"build: export produced an EMPTY mesh ({export.get('faces_in', 0):,} faces in, exact part "
                          f"{0.0 if P is None else round(P.volume(), 1)} mm3; first pass {export.get('first_pass')}, "
                          f"fallback {export.get('simplify_fallback')}): not checked, no STL written")
    if export.get("lost_mm3"):
        raise ExportError(f"build: export LOST {export['lost_mm3']} of the part's {export.get('exact_mm3')} mm3 (welded {export.get('volume_mm3')} "
                          f"mm3; open shells kept {export.get('open_kept')}, dropped {export.get('dropped_shells', [])[:4]}): not checked, no STL written")


# -------------------------------------------------------------------------------------------------------- checks
def _solid_check_module():
    spec = importlib.util.spec_from_file_location("nox_solid_check", os.path.join(HERE, "..", "tools", "solid_check.py"))
    SC = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(SC)

    def _voxels(mesh, pitch, lo, shape):
        ax = [lo[k] + (np.arange(shape[k]) + 0.5) * pitch for k in range(3)]
        return voxelise(mesh, *ax)
    SC.voxels = _voxels
    return SC


def solid_check(mesh, drawn_meshes, thin_ok=()):
    return _solid_check_module().solid_check(mesh, drawn=drawn_meshes, thin_ok=thin_ok)


def function_check(P, part, layout=None):
    """drawn finish: every drawn body complete (exact). Organic finish: every functional skin present (voxels at the
    build pitch, without the free rim within skin_round_mm + 1 voxel of the design side, which the build rounds on
    purpose; 1 % allowance). Both: nothing in the cuts or outside the
    envelope (exact)."""
    in_cuts = (P ^ part.cuts_m).volume()
    in_keep = (P - (part.env_m)).volume()
    if layout is not None and getattr(layout, "_skin_fine", None) is not None:
        K, axes, p = layout._skin_fine
        Pv = voxelise(tm(P), *axes)
        skin = float(K.sum()) * p ** 3
        missing = float((K & ~Pv).sum()) * p ** 3
        ok = missing <= 0.01 * skin and max(in_cuts, in_keep) < 0.5
        return dict(skin_mm3=round(skin, 1), skin_missing_mm3=round(missing, 2), in_cuts_mm3=round(in_cuts, 2),
                    outside_env_mm3=round(in_keep, 2), ok=bool(ok))
    fin = part.drawn_m - part.cuts_m
    missing = (fin - P).volume()
    return dict(drawn_missing_mm3=round(missing, 2), in_cuts_mm3=round(in_cuts, 2), outside_env_mm3=round(in_keep, 2),
                ok=bool(max(missing, in_cuts, in_keep) < 0.5))


# ------------------------------------------------------------------------------------------------------ strength
# The rated number of a case (Settings.strength_measure; env NOX_STRENGTH_MEASURE overrides). The failure index of a point
# is max(in-layer von Mises / A_xy, across-layer sqrt((sigma_n+ / A_z)^2 + (tau_n / A_s)^2)); a measure turns the field of
# that index over the built PETG into one number per case (in-layer and across rated apart, as before):
#   peak       the old rating: the largest index at an element centre, elements touching a loaded or fixed node out. It does
#              not converge where the field is singular (re-entrant corners, the rod / PETG wedge at a socket mouth, voxel
#              staircases): T2's drawn node read 0.78 / 2.71 / 3.18 / 3.99 at h 1.4 / 1.2 / 1.0 / 0.8.
#   peak_sub   the largest index over the n^3 sub-points of every rated element (Settings.strength_sub = n).
#   skin1      peak with the elements on the part's surface (a face on void) left out.
#   pm:d       the theory of critical distances, point method (Taylor 2007): the index d mm under the surface, as the largest
#              index over the rated sub-points at least d deep (linear between the grid's depths).
#   vm:R       the TCD volume method (Bellett, Taylor et al. 2005: R = 1.54 L): the index averaged over the built PETG in a
#              ball of radius R mm, the largest average centred on a rated sub-point.
#   vmc:R      vm on the element centres alone (no sub-points).
#   hsv:V      the index exceeded over V mm3 of the rated PETG (the highly stressed volume).
#   pct:p      the p-th percentile of the index by volume over the rated PETG.
# Element (Settings.strength_element; env NOX_STRENGTH_ELEMENT): "q1" the trilinear brick, "im" with Wilson's incompatible
# modes (no parasitic shear in a wall one or two cells thick in bending).
STRENGTH_MEASURES = ("peak", "peak_sub", "skin1", "pm", "vm", "vmc", "hsv", "pct")


def _sub_local(n):
    """local coordinates of the n^3 sub-cell centres of an element, in the order (a, b, c) -> a n^2 + b n + c"""
    t = (np.arange(n) + 0.5) / n * 2.0 - 1.0
    return [(x, y, z) for x in t for y in t for z in t]


def strength_setting(layout, measure=None, element=None, sub=None):
    """(measure, element, sub) for strength(): the arguments, else the env (NOX_STRENGTH_MEASURE / _ELEMENT / _SUB), else the
    layout's Settings"""
    s = getattr(layout, "s", None)
    m = measure or os.environ.get("NOX_STRENGTH_MEASURE") or getattr(s, "strength_measure", "peak")
    e = element or os.environ.get("NOX_STRENGTH_ELEMENT") or getattr(s, "strength_element", "q1")
    n = int(sub or os.environ.get("NOX_STRENGTH_SUB") or getattr(s, "strength_sub", 2))
    return m, e, n


def strength_solve(layout, part_mesh=None, log=print, mask=None, element="q1", backend="auto", mg_tol=None, cases=None,
                   mem_gb=None):
    """the as-built voxel FE of strength(): the built cells, the solve of every real case (or the named ones) and what the
    measures need. Returns a dict (with fail when nothing built carries load)."""
    part = layout.part
    ins = getattr(part, "insert_cells", np.zeros(part.nel, bool))
    A = (np.asarray(mask, bool).ravel() if mask is not None else voxelise(part_mesh, *part.axes).ravel()) | ins   # inserts (rods) sit in their bores
    from .layout import floating_cells
    fixed_n = np.zeros(part.nshape, bool)
    for fx in part.supports.values():
        fixed_n |= fx.any(1).reshape(part.nshape)
    fl = floating_cells((A | layout.solid).reshape(part.shape), fixed_n).ravel()
    if fl.any():
        log(f"strength: {int(fl.sum())} cells of the built part are joined to no support at h {part.h} (a feature under the cell size): left out")
        A &= ~fl
    real = [c for c in layout.cases if not c.tie and (cases is None or c.name in cases)]
    if not (A & ~ins).any():
        # nothing built is joined to a support (10 Nov: scout_v4_frame, the export lost its 95 cm3 main shell, the 55 mm3 left
        # floated and argmax of an empty set ended the run with no result): a FAIL with its reason, never a crash
        why = (f"no built cell is joined to a support ({int(fl.sum())} floating cells, "
               f"{int(np.asarray(mask, bool).sum()) if mask is not None else 'mesh'} built): the part carries no load")
        return dict(fail=why)
    E = np.where(ins, getattr(part, "stiff", np.ones(part.nel)), np.where(A, 1.0, 1e-9))
    kw = dict(element=element)
    if mg_tol:
        kw["mg_tol"] = mg_tol
    if mem_gb:
        kw["mem_gb"] = mem_gb
    sol = Solver(part.shape, part.h, layout.C, part.supports, active=(A | layout.solid) & ~fl, backend=backend,
                 log=lambda s_: None, **kw)
    g = sol.grid
    F = np.zeros((part.ndof, len(real)))
    for q, c in enumerate(real):
        F[:, q] = c.F
        if c.fe is not None:
            F[:, q] += g.to_flat(g.scatter((A.astype(float)[:, None] * c.fe[None, :])[None]))[:, 0]
    U = sol.solve(E, F, [c.support for c in real], keys=[c.name for c in real]) if real else np.zeros((part.ndof, 0))
    del F
    edof = g.edof()
    enodes = edof[:, ::3] // 3
    hot = np.zeros(part.nn, bool)
    for c in real:
        if c.nodes is not None and len(c.nodes):
            hot[c.nodes] = True
    for fx in part.supports.values():
        hot[fx.any(1)] = True
    pet = A & ~ins                                                         # inserts carry load, are not PETG
    keep = pet & ~hot[enodes].any(1)
    return dict(part=part, A=A, ins=ins, pet=pet, keep=keep, real=real, U=U, edof=edof, sol=sol, ax=layout.build_axis,
                mat=layout.mat, C=layout.C, backend=sol.backend, dofs=sol.n_active_dofs, element=element)


_MVM = np.array([[1, -.5, -.5, 0, 0, 0], [-.5, 1, -.5, 0, 0, 0], [-.5, -.5, 1, 0, 0, 0],
                 [0, 0, 0, 3, 0, 0], [0, 0, 0, 0, 3, 0], [0, 0, 0, 0, 0, 3.]])


def _indices(sgm, ax, Axy, Az, As):
    lay = [k for k, (i, j) in {3: (0, 1), 4: (1, 2), 5: (2, 0)}.items() if ax in (i, j)]
    vm = np.sqrt(np.maximum(np.einsum("ei,ij,ej->e", sgm, _MVM, sgm), 0.0))
    sn = np.maximum(sgm[:, ax], 0.0)
    tau2 = sum(sgm[:, k] ** 2 for k in lay)
    return vm / Axy, np.sqrt((sn / Az) ** 2 + tau2 / As ** 2)


def case_fields(S, q, sub=2):
    """the index fields of case q over the PETG cells: in-layer and across at the element centres (nc,) and at the n^3
    sub-points (nc, n^3); with element "im" the condensed modes' strain is added at the sub-points (it is zero at the centre)"""
    part, sol = S["part"], S["sol"]
    c = S["real"][q]
    Axy, Az, As = allowables(S["mat"], c.cls)
    idx = np.where(S["pet"])[0]
    ue = S["U"][:, q][S["edof"][idx]]
    from .fem import hex_b, hex_g
    C = S["C"]
    f1c, f2c = _indices(ue @ (C @ sol.B0).T, S["ax"], Axy, Az, As)
    f1s = np.empty((len(idx), sub ** 3), np.float32)
    f2s = np.empty_like(f1s)
    for k, p in enumerate(_sub_local(sub)):
        Bp = hex_b(part.h, *p)
        if sol.R_im is not None:
            Bp = Bp + hex_g(part.h, *p) @ sol.R_im
        f1s[:, k], f2s[:, k] = _indices(ue @ (C @ Bp).T, S["ax"], Axy, Az, As)
    return idx, (f1c, f2c), (f1s, f2s)


class _SubGrid:
    """the sub-points of the grid's elements as a grid of pitch h / n: element (i, j, k) sub-point (a, b, c) at
    (n i + a, n j + b, n k + c)"""

    def __init__(self, part, n, solid_cells):
        self.n, self.h = n, part.h
        self.hs = part.h / n
        self.shape0 = tuple(part.shape)
        self.shape = tuple(int(v) * n for v in part.shape)
        self.lo = np.array([ax_[0] for ax_ in part.axes]) - part.h / 2.0
        so = np.asarray(solid_cells, bool).reshape(part.shape)
        self.solid = np.repeat(np.repeat(np.repeat(so, n, 0), n, 1), n, 2)
        self._depth = None

    def put(self, idx, vals, fill=0.0):
        """element values (len(idx), n^3) -> a sub-grid array"""
        n = self.n
        out = np.full(self.shape, fill, np.float32)
        i, j, k = np.unravel_index(idx, self.shape0)
        for s_, (a, b, c) in enumerate([(a, b, c) for a in range(n) for b in range(n) for c in range(n)]):
            out[n * i + a, n * j + b, n * k + c] = vals[:, s_]
        return out

    def depth(self):
        """depth under the part's surface (inserts count as material) of every sub-point, mm"""
        if self._depth is None:
            pad = np.pad(self.solid, 1, constant_values=False)
            self._depth = (ndi.distance_transform_edt(pad)[1:-1, 1:-1, 1:-1] * self.hs - self.hs / 2.0).astype(np.float32)
        return self._depth

    def pos(self, flat):
        ijk = np.array(np.unravel_index(flat, self.shape), float)
        return self.lo + (ijk + 0.5) * self.hs


def _ball(R, hs):
    r = int(np.floor(R / hs + 1e-9))
    d = np.arange(-r, r + 1) * hs
    X, Y, Z = np.meshgrid(d, d, d, indexing="ij")
    return ((X * X + Y * Y + Z * Z) <= R * R + 1e-9).astype(np.float32)


def _conv(a, k):
    if k.size == 1:
        return a * float(k.ravel()[0])
    from scipy.signal import fftconvolve
    return fftconvolve(a, k, mode="same")


def parse_measure(m):
    nm, _, arg = str(m).partition(":")
    if nm not in STRENGTH_MEASURES:
        raise ValueError(f"strength measure {m!r}: one of {STRENGTH_MEASURES} (pm, vm, vmc, hsv, pct with :arg)")
    if nm in ("pm", "vm", "vmc", "hsv", "pct") and not arg:
        raise ValueError(f"strength measure {m!r} needs its argument (pm:0.5, vm:1.54, hsv:1, pct:99.9)")
    return nm, (float(arg) if arg else None)


def field_measures(S, q, measures, sub=2, G=None):
    """every measure of `measures` on case q: {measure: (inlayer, across, at)}"""
    part = S["part"]
    keep = S["keep"]
    idx, (f1c, f2c), (f1s, f2s) = case_fields(S, q, sub)
    kp = keep[idx]
    state = {}

    def cen():
        if "cen" not in state:
            state["cen"] = part.cell_centres()
        return state["cen"]

    def sub_grid():
        if "G" not in state:
            state["G"] = G if G is not None else _SubGrid(part, sub, S["A"])
            Gs = state["G"]
            state["keep_s"] = Gs.put(idx[kp], np.ones((int(kp.sum()), sub ** 3), np.float32)) > 0
            state["pet_s"] = Gs.put(idx, np.ones((len(idx), sub ** 3), np.float32)) > 0
        return state["G"]

    def sg(key, arr):
        if key not in state:
            state[key] = sub_grid().put(idx, arr)
        return state[key]
    out = {}
    for m in measures:
        nm, arg = parse_measure(m)
        res = []
        for f_c, f_s, key in ((f1c, f1s, "f1"), (f2c, f2s, "f2")):
            if nm in ("peak", "skin1"):
                ok = kp
                if nm == "skin1":
                    if "inner" not in state:
                        so = np.pad(S["A"].reshape(part.shape), 1)
                        state["inner"] = ndi.binary_erosion(so, structure=ndi.generate_binary_structure(3, 1))[1:-1, 1:-1, 1:-1].ravel()
                    ok = kp & state["inner"][idx]
                if not ok.any():
                    res.append((None, None)); continue
                j = int(np.argmax(np.where(ok, f_c, -1.0)))
                res.append((float(f_c[j]), cen()[idx[j]]))
                continue
            if nm == "vmc":
                so = np.zeros(part.nel, np.float32); so[idx] = f_c
                pm_ = np.zeros(part.nel, np.float32); pm_[idx] = 1.0
                kc = np.zeros(part.nel, bool); kc[idx[kp]] = True
                k = _ball(arg, part.h)
                num = _conv(so.reshape(part.shape), k); den = _conv(pm_.reshape(part.shape), k)
                av = np.where(kc.reshape(part.shape) & (den > 0.5), num / np.maximum(den, 1e-6), -1.0)
                j = int(np.argmax(av))
                res.append((float(av.flat[j]) if av.flat[j] >= 0 else None, cen()[j]))
                continue
            Gs = sub_grid()
            keep_s, pet_s = state["keep_s"], state["pet_s"]
            F_ = sg(key, f_s)
            if nm == "peak_sub":
                v = np.where(keep_s, F_, -1.0)
                j = int(np.argmax(v))
                res.append((float(v.flat[j]) if v.flat[j] >= 0 else None, Gs.pos(j)))
            elif nm == "pm":
                D = Gs.depth()
                dd, ff = D[keep_s], F_[keep_s]
                if not len(ff):
                    res.append((None, None)); continue
                # the envelope M(d) = the largest index at least d deep, linear between the grid's depths
                ud, inv = np.unique(dd, return_inverse=True)
                mx = np.full(len(ud), -1.0)
                np.maximum.at(mx, inv, ff)
                env = np.maximum.accumulate(mx[::-1])[::-1]
                if arg <= ud[0]:
                    val = env[0]
                elif arg >= ud[-1]:
                    val = env[-1]
                else:
                    i1 = int(np.searchsorted(ud, arg)); i0 = i1 - 1
                    t = (arg - ud[i0]) / (ud[i1] - ud[i0])
                    val = (1 - t) * env[i0] + t * env[i1]
                v = np.where(keep_s & (D >= min(arg, float(ud[-1])) - 1e-6), F_, -1.0)
                j = int(np.argmax(v))
                res.append((float(val), Gs.pos(j)))
            elif nm == "vm":
                kk = _ball(arg, Gs.hs)
                num = _conv(np.where(pet_s, F_, 0.0).astype(np.float32), kk)
                den = _conv(pet_s.astype(np.float32), kk)
                av = np.where(keep_s & (den > 0.5), num / np.maximum(den, 1e-6), -1.0)
                j = int(np.argmax(av))
                res.append((float(av.flat[j]) if av.flat[j] >= 0 else None, Gs.pos(j)))
            elif nm in ("hsv", "pct"):
                ff = np.sort(F_[keep_s])[::-1]
                if not len(ff):
                    res.append((None, None)); continue
                n_ = int(np.ceil(arg / Gs.hs ** 3)) if nm == "hsv" else int(np.ceil((1.0 - arg / 100.0) * len(ff)))
                res.append((float(ff[min(max(n_, 1), len(ff)) - 1]), None))
        (v1, at1), (v2, at2) = res
        at = at1 if (v1 or 0) >= (v2 or 0) else at2
        out[m] = (v1, v2, None if at is None else np.round(np.asarray(at, float), 1).tolist())
    return out


def strength(layout, part_mesh=None, log=print, mask=None, measure=None, element=None, sub=None):
    """as-built voxel FE on the layout grid: every real load case at nominal loads, transversely isotropic material,
    failure indices in-layer (von Mises / A_xy) and across layers (sqrt((sigma_n+ / A_z)^2 + (tau_n / A_s)^2)), each case
    rated by the measure (strength_setting: Settings.strength_measure / strength_element / strength_sub, or the env
    NOX_STRENGTH_MEASURE / _ELEMENT / _SUB; "peak" with "q1", the largest index at an element centre with the elements
    touching a loaded or fixed node left out, is the old rating; STRENGTH_MEASURES above). The material is the built mesh
    voxelised, or a cell mask (the early check on the layout's own field, topo/run.py early_check)."""
    measure, element, sub = strength_setting(layout, measure, element, sub)
    parse_measure(measure)
    S = strength_solve(layout, part_mesh, log=log, mask=mask, element=element)
    if S.get("fail"):
        log(f"strength: FAIL: {S['fail']}")
        return dict(rows=[], worst=None, worst_case=None, worst_at=None, ok=False, fail=S["fail"], measure=measure,
                    element=element)
    keep = S["keep"]
    rows = []
    G = None if parse_measure(measure)[0] in ("peak", "skin1", "vmc") else _SubGrid(S["part"], sub, S["A"])
    for q, c in enumerate(S["real"]):
        if c.cls is None:
            continue
        if not keep.any():                                                 # every built cell touches a load or a support
            rows.append(dict(case=c.name, cls=c.cls, inlayer=None, across=None, at=None)); continue
        v1, v2, at = field_measures(S, q, [measure], sub=sub, G=G)[measure]
        rows.append(dict(case=c.name, cls=c.cls, inlayer=None if v1 is None else round(v1, 3),
                         across=None if v2 is None else round(v2, 3), at=at))
    rated = [r for r in rows if r["inlayer"] is not None]
    worst = max(rated, key=lambda r: max(r["inlayer"], r["across"] or 0.0)) if rated else None
    fail = None if worst is not None or not rows else "no built cell away from the loads and supports to rate"
    wv = None if worst is None else max(worst["inlayer"], worst["across"] or 0.0)
    log(f"strength: worst index {wv:.2f} in '{worst['case']}' at {worst['at']} ({measure}, {element})"
        if worst else f"strength: FAIL: {fail}" if fail else "strength: no classed load cases")
    return dict(rows=rows, worst=wv, worst_case=None if worst is None else worst["case"],
                worst_at=None if worst is None else worst["at"], ok=fail is None, measure=measure, element=element,
                **({"fail": fail} if fail else {}))


# ------------------------------------------------------------------------------------------------------ outputs
def render(mesh, path, title="", info=""):
    """one PNG, four views, overhangs > 45 deg red, bed (z min) blue: the print-preview look of render_preview.py."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    m = mesh
    if len(m.faces) > 250_000:
        try:
            m = m.simplify_quadric_decimation(face_count=250_000)
        except Exception:
            pass
    n = m.face_normals
    ns = m.vertex_normals[m.faces].mean(1)                                # smooth shading: no marching-cubes moire
    ns /= np.maximum(np.linalg.norm(ns, axis=1, keepdims=True), 1e-12)
    lo, hi = m.bounds
    fig = plt.figure(figsize=(16, 4.6), dpi=130)
    views = [(25, -60, "iso"), (25, 120, "iso back"), (90, -90, "top"), (-60, -60, "underside")]
    for i, (el, az, nm) in enumerate(views):
        ax = fig.add_subplot(1, 4, i + 1, projection="3d")
        a, e = np.radians(az), np.radians(el)
        cam = np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])
        shade = 0.35 + 0.65 * np.clip(ns @ (cam / np.linalg.norm(cam)), 0, 1)
        base = np.tile([0.80, 0.80, 0.78], (len(n), 1))
        down = n[:, 2] < -np.cos(np.radians(45))
        bed = down & (m.triangles_center[:, 2] < lo[2] + 0.2)
        base[down & ~bed] = [0.90, 0.35, 0.28]
        base[bed] = [0.30, 0.48, 0.90]
        col = np.clip(base * shade[:, None], 0, 1)
        ax.add_collection3d(Poly3DCollection(m.triangles, facecolors=col, edgecolors=col, linewidths=0.1))
        c, r = (lo + hi) / 2, (hi - lo).max() / 2
        ax.set_xlim(c[0] - r, c[0] + r); ax.set_ylim(c[1] - r, c[1] + r); ax.set_zlim(c[2] - r, c[2] + r)
        ax.set_box_aspect((1, 1, 1), zoom=1.3)
        ax.view_init(elev=el, azim=az)
        ax.set_axis_off()
        ax.set_title(nm, fontsize=9)
    fig.suptitle(f"{title}\n{info}", fontsize=10)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def export_view_mesh(mesh, path, faces=120_000):
    """a decimated copy for the web viewer (binary STL, < ~6 MB)."""
    m = mesh
    if len(m.faces) > faces:
        try:
            m = m.simplify_quadric_decimation(face_count=faces)
        except Exception:
            pass
    m.export(path)
    return len(m.faces)


def _trim():
    """collect the garbage and hand the freed heap back to the system (glibc malloc_trim): the export leaves GBs in reference
    cycles (trimesh's meshes) that only the cyclic collector frees, and the gate came after it with all of it held (10 Nov,
    scout_v4_frame: 5.3 GB held after the export, 1.2 GB after this)"""
    import gc
    gc.collect()
    try:
        import ctypes
        ctypes.CDLL("libc.so.6").malloc_trim(0)
    except Exception:
        pass


def _build_fit(P, layout, faces, log, when):
    from .audit import build_fit, peak_reset
    _trim()
    b = np.asarray(P.bounding_box(), float)
    rep = build_fit(b[:3], b[3:], layout.s.mem_limit_gb, faces=faces, log=log, hard=layout.s.audit != "off", when=when)
    peak_reset()                                                # the steps' own peak from here (audit.build_measured)
    return rep


def build_and_check(layout, out_dir, name, clip_margin=0.5, pitch=None, log=print, extra=None):
    """surface -> exact part -> every check -> STL, preview PNG, viewer STL, result.json. Returns the result dict."""
    os.makedirs(out_dir, exist_ok=True)
    part = layout.part
    t0 = time.time()
    gm = surface(layout, pitch=pitch or layout.s.build_pitch or None, clip_margin=clip_margin, log=log)
    P, bod = assemble(layout, gm, log=log)
    nf = len(gm.faces) if hasattr(gm, "faces") else 0
    del gm
    try:
        # memory of the steps on the gate grid (export cleanup, solid check) before they start (10 Nov: scout_v4_frame, the
        # runner killed twice right after the export): over Settings.mem_limit_gb the result says so (status mem_refused)
        # the cleanup's gate grid and the export never stand at once (24 Nov: their sum refused the frame with the probe base
        # twice, 15.2 GB, where each alone is under 9): the grid is freed and the heap trimmed before the export, the export's
        # garbage before the solid check, and the measured peak of each step goes into the result beside its estimate
        from .audit import build_measured
        mem = [_build_fit(P, layout, nf, log, "before the export cleanup")]
        if getattr(layout.s, "export_pose", ""):
            P, cleanup = posed_cleanup(P, part, layout.s.export_pose, log=log)     # (P back in the part's frame: the checks read it there)
        else:
            P, cleanup = export_cleanup(P, part, log=log)
        _trim()
        mem[0]["cleanup_gb"] = build_measured(dict(mem[0]), log=lambda s_: None).get("measured_gb")
        PT, export = export_mesh(P, log=log)
        build_measured(mem[0], log=log)                                             # the peak of the cleanup and the export
        if PT is not None and len(PT.faces):
            mem.append(_build_fit(P, layout, 0, log, "before the solid check"))     # the export is done: the gate grid is what is left
    except MemoryRefused as e:
        why = e.info.get("fail") or str(e)
        log(f"MEMORY REFUSED: {why}")
        res = dict(name=name, engine="nox/topo", status="mem_refused", fail=why, solid_ok=False, watertight=False,
                   strength=dict(rows=[], worst=None, worst_case=None, worst_at=None, ok=False, fail=why), mass_g=None,
                   memory_build=e.info, bodies=bod, volume_mm3=round(P.volume(), 1), layout=layout.meta(), grid=part.summary(),
                   build_s=round(time.time() - t0, 1), **{k_: v_ for k_, v_ in (extra or {}).items() if k_ not in ("name", "engine")})
        with open(os.path.join(out_dir, "result.json"), "w") as fh:
            json.dump(res, fh, indent=1, default=_json_default)
        log("RESULT " + json.dumps(dict(name=name, solid_ok=False, status="mem_refused"), default=_json_default))
        return res, None
    try:
        require_mesh(PT, export, P)
    except ExportError as e:
        # a failed export is a FAIL result with its reason, never a run that ends with no result.json (10 Nov)
        log(f"ERROR {e}")
        res = dict(name=name, engine="nox/topo", status="export_fail", fail=str(e), solid_ok=False, watertight=False,
                   strength=dict(rows=[], worst=None, worst_case=None, worst_at=None, ok=False, fail=str(e)), mass_g=None,
                   export=export, bodies=bod, export_cleanup=cleanup, volume_mm3=round(P.volume(), 1), layout=layout.meta(),
                   grid=part.summary(), build_s=round(time.time() - t0, 1), **{k_: v_ for k_, v_ in (extra or {}).items() if k_ not in ("name", "engine")})
        with open(os.path.join(out_dir, "result.json"), "w") as fh:
            json.dump(res, fh, indent=1, default=_json_default)
        log("RESULT " + json.dumps(dict(name=name, solid_ok=False, status="export_fail"), default=_json_default))
        return res, None
    drawn_fin = tm(part.drawn_m - part.cuts_m)
    ok_solid, solid = solid_check(PT, [drawn_fin], thin_ok=[tm(m - part.cuts_m) for m in getattr(part, "thin_ok", [])])
    from .audit import build_measured as _bm
    _bm(mem[-1], log=log)
    log(f"solid check: {'PASS' if ok_solid else 'FAIL'} {json.dumps(solid)[:600]}")
    fc = function_check(P, part, layout)
    log(f"function check: {fc}")
    st = strength(layout, PT, log=log)
    mass = P.volume() / 1000.0 * layout.mat.density
    stl = os.path.join(out_dir, f"{name}.stl")
    if cleanup.get("z_shift") is not None:      # export_pose: the file is the part in the print pose the cleanup read (its own export)
        PTb, exb = export_mesh(P.translate([0.0, 0.0, cleanup["z_shift"]]), log=log)
        if PTb is None or not len(PTb.faces):
            PTb = PT.copy(); PTb.apply_translation([0.0, 0.0, cleanup["z_shift"]])
        PTb.export(stl)
        del PTb
    else:
        PT.export(stl)
    view = os.path.join(out_dir, f"{name}_view.stl")
    nview = export_view_mesh(PT, view)
    info = (f"{mass:.1f} g | solid check {'PASS' if ok_solid else 'FAIL'} | worst index "
            f"{st['worst'] if st['worst'] is None else round(st['worst'], 2)} | min member {layout.s.min_member_mm} mm")
    png = os.path.join(out_dir, "preview.png")
    try:
        render(PT, png, title=f"{name} (nox/topo)", info=info)
    except Exception as e:                                                # a preview must never sink a run
        log(f"render failed: {e}")
        png = None
    res = dict(name=name, engine="nox/topo", solid_ok=bool(ok_solid and export["watertight"]), solid=solid, function_check=fc,
               strength=st, mass_g=round(mass, 2), watertight=bool(export["watertight"]), export=export, bodies=bod,
               volume_mm3=round(P.volume(), 1), drawn_g=round((part.drawn_m - part.cuts_m).volume() / 1000.0 *
                                                               layout.mat.density, 2),
               export_cleanup=cleanup, memory_build=mem,
               stl=os.path.basename(stl), view_stl=os.path.basename(view), view_faces=nview,
               preview=None if png is None else os.path.basename(png), layout=layout.meta(),
               grid=part.summary(), build_s=round(time.time() - t0, 1))
    if extra:
        res.update(extra)
    with open(os.path.join(out_dir, "result.json"), "w") as fh:
        json.dump(res, fh, indent=1, default=_json_default)
    log("RESULT " + json.dumps(dict(name=name, solid_ok=res["solid_ok"], mass_g=res["mass_g"], worst=st["worst"],
                                    function_ok=fc["ok"], bodies=bod["bodies"]), default=_json_default))
    return res, PT


def _json_default(o):
    if isinstance(o, (np.integer,)):
        return int(o)
    if isinstance(o, (np.floating,)):
        return float(o)
    if isinstance(o, np.ndarray):
        return o.tolist()
    if isinstance(o, (set, tuple)):
        return list(o)
    return str(o)
