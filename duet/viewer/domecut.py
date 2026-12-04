"""A dome's inside, for the page's dome viewer only. The print file is one solid STL; its walls, skins and gyroid infill are
slicer settings. This models what the slicer lays down and never writes to a print file.

    model(V, F, seat, out, fill, walls) -> the dome in its print frame (crown up, the screw's axis on z, z = 0 on the bed, the
        cut plane y = 0 turned to the fullest section): whole, half (its y >= 0 outer surface), the cut face's wall and
        skin, and sparse (each layer's sparse region: the page draws the infill's lines on the cut face and meshes the
        gyroid's mid surface inside it itself, a few KB a dome instead of meshes), plus the frame, sizes and cut areas

Slicer model (E): Bambu Studio, 0.2 mm layers sliced at mid height, walls x 0.45 mm round every contour (the outside and the
screw's counterbore and hole), top 3 and bottom 2 solid layers (a point is top skin when any of the 3 layers above lacks
material there, bottom skin for the 2 below), the rest sparse gyroid. Bambu Studio's gyroid (src/libslic3r/Fill/
FillGyroid.cpp): each layer draws the curve sin x cos y + sin y cos z + sin z cos x = 0 in coordinates scaled by
s = spacing / (2.44 x density), so one cell is 2 pi s, with spacing = width - layer (1 - pi / 4) for a 0.45 line.
"""
import math
import numpy as np
import manifold3d as mf

LAYER, WIDTH, TOP, BOTTOM = 0.2, 0.45, 3, 2
SPACING = WIDTH - LAYER * (1 - math.pi / 4)
ADJUST = 2.44                                               # FillGyroid::DensityAdjust
EMPTY = (np.zeros((0, 3)), np.zeros((0, 3), np.int64))


def cell(fill):
    """one gyroid cell (mm) at this infill fraction"""
    return 2 * math.pi * SPACING / (ADJUST * fill)


def _manifold(V, F):
    return mf.Manifold(mf.Mesh(vert_properties=np.asarray(V, np.float32), tri_verts=np.asarray(F, np.uint32)))


def _arrays(M):
    m = M.to_mesh()
    return np.asarray(m.vert_properties[:, :3], np.float64), np.asarray(m.tri_verts, np.int64)


def _keep(V, F, ok):
    F = F[ok]
    if not len(F): return EMPTY
    used = np.unique(F)
    remap = -np.ones(len(V), np.int64); remap[used] = np.arange(len(used))
    return V[used], remap[F]


def _basis(out):
    z = np.asarray(out, float); z /= np.linalg.norm(z)
    a = np.array([0.0, 0.0, 1.0]) if abs(z[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
    x = np.cross(a, z); x /= np.linalg.norm(x)
    return np.stack([x, np.cross(z, x), z])                                         # rows: x, y, z


def frame(V, F, seat, out, step=3):
    """world -> print frame (4 x 4): z along the screw's out axis (crown up) with the axis through its seat, the cut plane
    (y = 0) turned about the axis to the fullest section (clear of the collar slots), z = 0 on the dome's foot (the bed)"""
    R0 = _basis(out); s = np.asarray(seat, float)
    P = (np.asarray(V, float) - s) @ R0.T
    best = (-1.0, 0.0)
    for deg in range(0, 180, step):
        a = math.radians(deg); c, si = math.cos(a), math.sin(a)
        Q = np.stack([P[:, 0] * c + P[:, 1] * si, P[:, 2], P[:, 0] * si - P[:, 1] * c], 1)      # the plane y' = 0 -> z = 0
        ar = _manifold(Q, F).slice(0.0).area()
        if ar > best[0] + 1e-6: best = (ar, a)
    c, si = math.cos(best[1]), math.sin(best[1])
    R = np.array([[c, si, 0], [-si, c, 0], [0, 0, 1.0]]) @ R0
    z0 = float(((np.asarray(V, float) - s) @ R[2]).min())
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = -R @ s - np.array([0, 0, z0])
    return T


def _gyroid(X, Y, Z, s):
    x, y, z = X / s, Y / s, Z / s
    sx, cx, sy, cy, sz, cz = np.sin(x), np.cos(x), np.sin(y), np.cos(y), np.sin(z), np.cos(z)
    g = sx * cy + sy * cz + sz * cx
    return g, (cx * cy - sz * sx) / s, (cy * cz - sx * sy) / s, (cz * cx - sy * sz) / s


def layers(M, walls):
    """per layer: the slice P, the region inside the walls I and the sparse region S (CrossSections)"""
    n = int(math.ceil(M.bounding_box()[5] / LAYER - 1e-6))
    P = [M.slice((i + 0.5) * LAYER) for i in range(n)]
    I = [p.offset(-walls * WIDTH, mf.JoinType.Round, 2.0, 48) for p in P]
    E = mf.CrossSection()
    S = []
    for i in range(n):
        s = I[i]
        for j in list(range(i + 1, i + 1 + TOP)) + list(range(i - BOTTOM, i)):
            s = s ^ (P[j] if 0 <= j < n else E)
        S.append(s)
    return P, I, S


def _poly_x(cs):
    """the x intervals where the line y = 0 is inside a CrossSection"""
    xs = []
    for poly in cs.to_polygons():
        p = np.asarray(poly, float)
        if len(p) < 3: continue
        q = np.roll(p, -1, 0)
        hit = (p[:, 1] > 0) != (q[:, 1] > 0)
        t = p[hit, 1] / (p[hit, 1] - q[hit, 1])
        xs.extend((p[hit, 0] + t * (q[hit, 0] - p[hit, 0])).tolist())
    xs = sorted(xs)
    return [(xs[i], xs[i + 1]) for i in range(0, len(xs) - 1, 2)]


def _sub(a, b):
    """intervals a less intervals b"""
    out = []
    for x0, x1 in a:
        cur = [(x0, x1)]
        for b0, b1 in b:
            nxt = []
            for c0, c1 in cur:
                if b1 <= c0 or b0 >= c1: nxt.append((c0, c1)); continue
                if b0 > c0: nxt.append((c0, b0))
                if b1 < c1: nxt.append((b1, c1))
            cur = nxt
        out += cur
    return [(x0, x1) for x0, x1 in out if x1 - x0 > 1e-4]


def _rects(by_layer):
    """each layer's x intervals as (x, z) rectangles one layer tall, unioned"""
    rs = [[(x0, i * LAYER), (x1, i * LAYER), (x1, (i + 1) * LAYER), (x0, (i + 1) * LAYER)]
          for i, iv in enumerate(by_layer) for x0, x1 in iv]
    return mf.CrossSection(rs, mf.FillRule.NonZero) if rs else mf.CrossSection()


def _face(cs):
    """a CrossSection in the (x, z) plane -> triangles on y = 0 facing -y (the side the cut is seen from)"""
    polys = [np.asarray(p, float) for p in cs.to_polygons() if len(p) >= 3]
    if not polys: return EMPTY
    tri = np.asarray(mf.triangulate(polys), np.int64)
    P2 = np.concatenate(polys)
    V = np.stack([P2[:, 0], np.zeros(len(P2)), P2[:, 1]], 1)
    flip = np.cross(V[tri[:, 1]] - V[tri[:, 0]], V[tri[:, 2]] - V[tri[:, 0]])[:, 1] > 0
    tri[flip] = tri[flip][:, [0, 2, 1]]
    return V, tri


def cut_face(P, I, S, s, dx=0.01):
    """the y = 0 section of the print, layer by layer: wall, skin, and the infill's lines (WIDTH across, in the layer)"""
    wall, skin, fill = [], [], []
    for i in range(len(P)):
        p, q, r = _poly_x(P[i]), _poly_x(I[i]), _poly_x(S[i])
        wall.append(_sub(p, q)); skin.append(_sub(q, r))
        z = (i + 0.5) * LAYER
        iv = []
        for x0, x1 in r:
            xs = np.arange(x0, x1 + dx, dx)
            if len(xs) < 2: continue
            g, gx, gy, _ = _gyroid(xs, np.zeros_like(xs), np.full_like(xs, z), s)
            on = np.abs(g) / np.maximum(np.hypot(gx, gy), 1e-9) < WIDTH / 2          # within half a line of the layer's curve
            e = np.flatnonzero(np.diff(np.r_[0, on.astype(np.int8), 0]))
            iv += [(float(xs[a]), float(min(xs[b - 1] + dx, x1))) for a, b in zip(e[::2], e[1::2])]
        fill.append(iv)
    return {"wall": _rects(wall), "skin": _rects(skin), "infill": _rects(fill)}, _rects([_poly_x(x) for x in S])


def section_y0(M):
    """the section of a solid by the plane y = 0, as a CrossSection in (x, z)"""
    V, F = _arrays(M)
    return _manifold(np.stack([V[:, 0], V[:, 2], -V[:, 1]], 1), F).slice(0.0)            # (x, y, z) -> (x, z, -y)


def sparse_loops(S, ymin=-2.0, tol=0.02):
    """each layer's sparse region on the y >= ymin side (the page's gyroid grid reaches just past the cut), its loops
    simplified within tol mm, as flat [x0, y0, x1, y1, ...] lists in 0.01 mm: the page meshes the gyroid inside them"""
    H = mf.CrossSection.square([2000.0, 2000.0]).translate([-1000.0, ymin])
    out = []
    for c in S:
        c = (c ^ H).simplify(tol)
        out.append([np.round(np.asarray(p, float) * 100).astype(int).ravel().tolist() for p in c.to_polygons() if len(p) >= 3])
    return out


def _simplify(M, target):
    """manifold edge collapse toward target triangles, the tolerance raised step by step (shape kept within it)"""
    bb = M.bounding_box(); diag = float(np.linalg.norm(np.subtract(bb[3:], bb[:3]))) or 1.0
    S, n, tol = M, M.num_tri(), diag * 2e-4
    for _ in range(40):
        if n <= target or tol > diag * 0.02: break
        S2 = S.simplify(tol); n2 = S2.num_tri()
        if n2 == 0: break
        if n2 > n * 0.97: tol *= 1.5
        if n2 < n: S, n = S2, n2
    return S


def model(Vw, Fw, seat, out, fill, walls, t_whole=1600, t_half=1100):
    """the whole dome, its y >= 0 half and the modelled inside, all in the print frame (see the module's note)"""
    T = frame(Vw, Fw, seat, out)
    V = np.asarray(Vw, float) @ T[:3, :3].T + T[:3, 3]
    D = _manifold(V, Fw)
    if D.status() != mf.Error.NoError or D.num_tri() == 0: raise ValueError(f"the dome mesh is not a closed solid ({D.status()})")
    s = SPACING / (ADJUST * fill)
    P, I, S = layers(D, walls)
    cf, sparse = cut_face(P, I, S, s)
    sec = section_y0(D)                          # the cut follows the smooth STL: steps past it are trimmed, gaps go to the wall
    cf["wall"] = (cf["wall"] + (sec - (cf["wall"] + cf["skin"] + sparse))) ^ sec
    cf["skin"] = cf["skin"] ^ sec
    cf["infill"] = cf["infill"] ^ sec
    res = {"T": T, "zs": float((T[:3, :3] @ np.asarray(seat, float) + T[:3, 3])[2]), "top": float(V[:, 2].max()),
           "r": float(np.hypot(V[:, 0], V[:, 1]).max()), "cell": cell(fill), "layers": len(P),
           "areas": {k: float(cf[k].area()) for k in ("wall", "skin", "infill")}, "sparse_area": float((sparse ^ sec).area())}
    res["whole"] = _arrays(_simplify(D, t_whole))
    hv, hf = _arrays(_simplify(D.trim_by_plane([0.0, 1.0, 0.0], 0.0), t_half))
    res["half"] = _keep(hv, hf, ~np.all(np.abs(hv[hf][:, :, 1]) < 1e-4, axis=1))          # the flat cap goes: the cut face replaces it
    for k in ("wall", "skin"): res[k] = _face(cf[k])                 # the infill's lines: the page draws them from sparse
    bb = D.bounding_box()
    res["sparse"] = {"lh": LAYER, "w": WIDTH, "s": round(s, 6), "q": 0.01, "bb": [round(bb[0], 3), round(bb[3], 3), round(bb[4], 3)],
                     "loops": sparse_loops(S)}
    return res
