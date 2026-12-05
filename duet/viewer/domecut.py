"""A dome's or bumper's inside, for the page's dome viewer only. The print file is one solid STL; its walls, skins and infill
are slicer settings. This models what the slicer lays down and never writes to a print file.

    bumper(V, F, zones, solid, plate) -> a V2 bumper (hex core, 4 Dec) from its print file as saved: see bumper() and the
        V2 note below; model() is the old gyroid domes' path, kept for a gyroid dome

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
    res["sparse"] = {"law": "gyroid", "lh": LAYER, "w": WIDTH, "s": round(s, 6), "q": 0.01,
                     "bb": [round(bb[0], 3), round(bb[3], 3), round(bb[4], 3)], "loops": sparse_loops(S)}
    return res


# ---------------------------------------------------------------- V2 bumpers (4 Dec): hex-core, from their print files
# The V2 bumpers (duet/bumpers/print_v2) print in TPU 95A with Bambu Studio's honeycomb sparse infill, which stacks the same
# pattern on every layer, so printed axis up it is a set of vertical hex walls. Cell flat-to-flat D = 2 x line spacing /
# density (E, from wall length per area: walls of one line at spacing s round hexagons D across fill 2 s / D of the plane;
# Bambu's honeycomb hex width is the same 2 s / density). The pattern's turn and phase on the bed are not modelled: the walls
# here run at 15, 75 and 135 deg to the cut (x), a cell centred on the axis (E). Modifiers as the README loads them: the solid
# modifier's region prints 100 % (solid), a cap modifier's region at its own honeycomb density; walls and skins come from the
# whole part, as Bambu Studio merges regions that share one wall setting.
HEX_ANG = 45.0                                              # deg: the first wall's normal; walls at 15, 75 and 135 deg to x


def hex_cell(fill):
    """the honeycomb's cell flat-to-flat (mm) at this infill fraction (E)"""
    return 2 * SPACING / fill


def _hex_basis(D, ang=HEX_ANG):
    a = math.radians(ang)
    n = np.array([[math.cos(a + k * math.pi / 3), math.sin(a + k * math.pi / 3)] for k in range(3)])
    return n, D * n[0], D * n[1]


def hex_dist(X, Y, D, ang=HEX_ANG, o=(0.0, 0.0)):
    """distance (mm) from points to the nearest wall mid-line of the honeycomb, flat-to-flat D, a cell centred on o"""
    X = np.asarray(X, float) - o[0]; Y = np.asarray(Y, float) - o[1]
    n, b1, b2 = _hex_basis(D, ang)
    M = np.linalg.inv(np.stack([b1, b2], 1))
    u, v = M[0, 0] * X + M[0, 1] * Y, M[1, 0] * X + M[1, 1] * Y
    u0, v0 = np.floor(u), np.floor(v)
    best = np.full(X.shape, np.inf); cx = np.zeros(X.shape); cy = np.zeros(X.shape)
    for du in (0, 1):                                        # the nearest centre is a corner of the lattice cell (Voronoi = hex)
        for dv in (0, 1):
            px = (u0 + du) * b1[0] + (v0 + dv) * b2[0]; py = (u0 + du) * b1[1] + (v0 + dv) * b2[1]
            d2 = (X - px) ** 2 + (Y - py) ** 2
            m = d2 < best; best[m] = d2[m]; cx[m] = px[m]; cy[m] = py[m]
    h = np.max(np.abs((X - cx)[..., None] * n[:, 0] + (Y - cy)[..., None] * n[:, 1]), axis=-1)
    return D / 2 - h


def hex_edges(D, bb, ang=HEX_ANG, o=(0.0, 0.0)):
    """the honeycomb's wall mid-lines over bb [x0, y0, x1, y1] as rows [ax, ay, bx, by]: each cell owns three of its walls,
    its neighbours the other three; a cell centred on o"""
    n, b1, b2 = _hex_basis(D, ang)
    M = np.linalg.inv(np.stack([b1, b2], 1))
    x0, y0, x1, y1 = bb[0] - D - o[0], bb[1] - D - o[1], bb[2] + D - o[0], bb[3] + D - o[1]
    C = np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]]) @ M.T
    lo, hi = np.floor(C.min(0)).astype(int) - 1, np.ceil(C.max(0)).astype(int) + 1
    half = D / (2 * math.sqrt(3))
    out = []
    for i in range(lo[0], hi[0] + 1):
        for j in range(lo[1], hi[1] + 1):
            c = i * b1 + j * b2
            if not (x0 <= c[0] <= x1 and y0 <= c[1] <= y1): continue
            for k in range(3):
                m = c + D / 2 * n[k] + np.asarray(o, float); t = np.array([-n[k][1], n[k][0]])
                out.append([*(m - half * t), *(m + half * t)])
    return np.asarray(out, float).reshape(-1, 4)


def _clip_seg(e, polys, ymin=0.0):
    """the parameter intervals [t0, t1] of segment e = [ax, ay, bx, by] inside polys (even-odd) and at y >= ymin"""
    ax, ay, bx, by = e
    ex, ey = bx - ax, by - ay
    lo, hi = 0.0, 1.0
    if abs(ey) < 1e-12:
        if ay < ymin: return []
    else:
        t = (ymin - ay) / ey
        if ey > 0: lo = max(lo, t)
        else: hi = min(hi, t)
    if hi - lo < 1e-6: return []
    ts = [lo, hi]
    for p in polys:
        q = np.roll(p, -1, 0)
        dx_, dy_ = q[:, 0] - p[:, 0], q[:, 1] - p[:, 1]
        den = ex * dy_ - ey * dx_
        ok = np.abs(den) > 1e-12
        wx, wy = p[:, 0] - ax, p[:, 1] - ay
        with np.errstate(divide="ignore", invalid="ignore"):
            t = (wx * dy_ - wy * dx_) / den; s = (wx * ey - wy * ex) / den
        hit = ok & (t > lo) & (t < hi) & (s >= 0) & (s < 1)
        ts += t[hit].tolist()
    ts = sorted(ts)
    out = []
    for t0, t1 in zip(ts[:-1], ts[1:]):
        if t1 - t0 < 1e-6: continue
        tm = (t0 + t1) / 2; x, y = ax + tm * ex, ay + tm * ey
        inside = False
        for p in polys:
            q = np.roll(p, -1, 0)
            c = (p[:, 1] > y) != (q[:, 1] > y)
            with np.errstate(divide="ignore", invalid="ignore"):
                xc = (q[:, 0] - p[:, 0]) * (y - p[:, 1]) / (q[:, 1] - p[:, 1]) + p[:, 0]
            inside ^= bool(np.count_nonzero(c & (x < xc)) & 1)
        if inside:
            if out and abs(out[-1][1] - t0) < 1e-9: out[-1][1] = t1
            else: out.append([t0, t1])
    return out


def hex_mesh(sp):
    """the honeycomb's walls (mid surfaces) inside the y >= 0 half, from the sparse loops as the page gets them: each wall
    clipped to its zone's region layer by layer, a layer's piece stacked onto the one below when it is the same. The page's
    hexMesh does the same in the browser; this one is for the previews and the check"""
    lh, q, zones = sp["lh"], sp["q"], sp["zones"]
    L = [[np.asarray(lp, float).reshape(-1, 2) * q for lp in layer] for layer in sp["loops"]]
    Z = sp["zl"]
    bb = [sp["bb"][0], 0.0, sp["bb"][1], sp["bb"][2]]
    P, F = [], []

    def emit(e, t0, t1, z0, z1):
        ax, ay, bx, by = e
        a = (ax + t0 * (bx - ax), ay + t0 * (by - ay)); b = (ax + t1 * (bx - ax), ay + t1 * (by - ay))
        v = len(P)
        P.extend([(a[0], a[1], z0), (b[0], b[1], z0), (b[0], b[1], z1), (a[0], a[1], z1)])
        F.extend([(v, v + 1, v + 2), (v, v + 2, v + 3)])

    for zi, zn in enumerate(zones):
        E = hex_edges(zn["D"], bb, sp.get("ang", HEX_ANG), zn.get("o", (0.0, 0.0)))
        E = E[np.maximum(E[:, 1], E[:, 3]) >= 0]
        run = {}
        for li, layer in enumerate(L):
            polys = [lp for lp, z in zip(layer, Z[li]) if z == zi and len(lp) >= 3]
            nxt = {}
            if polys:
                pb = np.concatenate(polys); px0, py0 = pb.min(0); px1, py1 = pb.max(0)
                for ei, e in enumerate(E):
                    if max(e[0], e[2]) < px0 or min(e[0], e[2]) > px1 or max(e[1], e[3]) < py0 or min(e[1], e[3]) > py1: continue
                    for t0, t1 in _clip_seg(e, polys):
                        key = (ei, round(t0, 3), round(t1, 3))
                        nxt[key] = run.get(key, li)
            for key, l0 in run.items():
                if key not in nxt: emit(E[key[0]], key[1], key[2], l0 * lh, li * lh)
            run = nxt
        for key, l0 in run.items(): emit(E[key[0]], key[1], key[2], l0 * lh, len(L) * lh)
    return np.asarray(P, float).reshape(-1, 3), np.asarray(F, np.int64).reshape(-1, 3)


def _on_runs(xs, on, x1, dx):
    e = np.flatnonzero(np.diff(np.r_[0, on.astype(np.int8), 0]))
    return [(float(xs[a]), float(min(xs[b - 1] + dx, x1))) for a, b in zip(e[::2], e[1::2])]


def bumper(Vp, Fp, zones, solid=None, plate=None, walls=1, t_whole=1600, t_half=1100, dx=0.01):
    """a V2 bumper from its print file, as saved (crown up, the bed at z = 0, the screw axis on z, the screws on y = 0):
    zones [(infill fraction, modifier (V, F) or None)], the first the core; each later one a modifier region at its own
    honeycomb density (the Overseer foot's cap); solid: the solid modifier (V, F), printed 100 %; plate: a captured part
    (V, F) in this frame, drawn whole and cut. -> the bumper whole, its y >= 0 half, the cut face's wall, skin and solid, the
    plate, and each layer's sparse loops by zone (the page meshes the honeycomb inside them and draws its lines on the cut)"""
    D = _manifold(Vp, Fp)
    if D.status() != mf.Error.NoError or D.num_tri() == 0: raise ValueError(f"the bumper mesh is not a closed solid ({D.status()})")
    P, I, S = layers(D, walls)
    n = len(P)
    Ms = _manifold(*solid) if solid is not None else None
    Mz = [None] + [_manifold(*m) for _, m in zones[1:]]
    Ds = [round(hex_cell(r), 4) for r, _ in zones]           # as the page gets them
    SOL, REG = [], []
    for i in range(n):
        z = (i + 0.5) * LAYER
        s = S[i]
        so = (s ^ Ms.slice(z)) if Ms is not None else mf.CrossSection()
        rest = s - so
        regs = [None] * len(zones)
        for j in range(len(zones) - 1, 0, -1):
            r = rest ^ Mz[j].slice(z); regs[j] = r; rest = rest - r
        regs[0] = rest
        SOL.append(so); REG.append(regs)
    # the cut face (y = 0), layer by layer; the honeycomb is the same on every layer, so its "on a wall" test is one per zone.
    # Every layer cuts the walls at the same places, so where the cut falls in the pattern decides how many walls it shows: the
    # pattern's offset on the bed is unknown (E), so each zone's is the one whose cut crosses the walls' average share of the
    # plane (2 x 0.45 / D), the cut a typical one rather than one that runs between walls
    V = np.asarray(Vp, float)
    R = float(np.hypot(V[:, 0], V[:, 1]).max()) + 1.0
    gx = np.arange(-R, R + dx, dx)
    wall, skin, sol = [], [], []
    zsp = [[] for _ in zones]
    for i in range(n):
        p, q, r = _poly_x(P[i]), _poly_x(I[i]), _poly_x(S[i])
        wall.append(_sub(p, q)); skin.append(_sub(q, r)); sol.append(_poly_x(SOL[i]))
        for j, reg in enumerate(REG[i]): zsp[j].append(_poly_x(reg))

    def runs(on, ivs):
        out = []
        for x0, x1 in ivs:
            a, b = int(np.searchsorted(gx, x0)), int(np.searchsorted(gx, x1, "right"))
            if b - a >= 1: out += _on_runs(gx[a:b], on[a:b], x1, dx)
        return out

    ON, OFF = [], []
    for j, Dz in enumerate(Ds):
        tot = sum(x1 - x0 for layer in zsp[j] for x0, x1 in layer)
        want, best = 2 * WIDTH / Dz, None
        for k in range(48):
            o = (0.0, round(Dz * math.sqrt(3) * k / 48, 4))
            on = hex_dist(gx, np.zeros_like(gx), Dz, o=o) < WIDTH / 2
            got = sum(b - a for layer in zsp[j] for a, b in runs(on, layer)) / tot if tot > 0 else want
            if best is None or abs(got - want) < best[0] - 1e-9: best = (abs(got - want), o, on)
        OFF.append(best[1]); ON.append(best[2])
    zfill = [[runs(ON[j], layer) for layer in zsp[j]] for j in range(len(zones))]
    fill = [[iv for j in range(len(zones)) for iv in zfill[j][i]] for i in range(n)]
    cf = {"wall": _rects(wall), "skin": _rects(skin), "solid": _rects(sol), "infill": _rects(fill)}
    sparse = _rects([_poly_x(x) for x in S])                 # the solid region and every zone's sparse region
    sec = section_y0(D)
    cf["wall"] = (cf["wall"] + (sec - (cf["wall"] + cf["skin"] + sparse))) ^ sec
    for k in ("skin", "solid", "infill"): cf[k] = cf[k] ^ sec
    res = {"top": float(V[:, 2].max()), "r": float(np.hypot(V[:, 0], V[:, 1]).max()), "layers": n,
           "areas": {k: float(cf[k].area()) for k in ("wall", "skin", "solid", "infill")},
           "sparse_area": float(((sparse - cf["solid"]) ^ sec).area()),
           "zone_areas": [{"sparse": float((_rects(zsp[j]) ^ sec).area()), "infill": float((_rects(zfill[j]) ^ sec).area())}
                          for j in range(len(zones))]}
    res["whole"] = _arrays(_simplify(D, t_whole))
    hv, hf = _arrays(_simplify(D.trim_by_plane([0.0, 1.0, 0.0], 0.0), t_half))
    res["half"] = _keep(hv, hf, ~np.all(np.abs(hv[hf][:, :, 1]) < 1e-4, axis=1))
    for k in ("wall", "skin", "solid"): res[k] = _face(cf[k])
    if plate is not None:
        Pm = _manifold(*plate)
        res["plate"] = _arrays(Pm)
        pv, pf = _arrays(Pm.trim_by_plane([0.0, 1.0, 0.0], 0.0))
        res["plate_half"] = _keep(pv, pf, ~np.all(np.abs(pv[pf][:, :, 1]) < 1e-4, axis=1))
        res["plate_cut"] = _face(section_y0(Pm))
    bb = D.bounding_box()
    H = mf.CrossSection.square([2000.0, 2000.0]).translate([-1000.0, -0.5])        # the page meshes the walls at y >= 0
    loops, zl = [], []
    for i in range(n):
        ls, zs = [], []
        for j, reg in enumerate(REG[i]):
            c = (reg ^ H).simplify(0.02)
            for p in c.to_polygons():
                if len(p) >= 3: ls.append(np.round(np.asarray(p, float) * 100).astype(int).ravel().tolist()); zs.append(j)
        loops.append(ls); zl.append(zs)
    res["sparse"] = {"law": "hex", "lh": LAYER, "w": WIDTH, "q": 0.01, "ang": HEX_ANG,
                     "bb": [round(bb[0], 3), round(bb[3], 3), round(bb[4], 3)],
                     "zones": [{"rho": round(float(r), 4), "D": Dz, "o": list(o)} for (r, _), Dz, o in zip(zones, Ds, OFF)],
                     "loops": loops, "zl": zl}
    return res
