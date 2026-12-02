"""Duet geometry helpers (manifold3d solids -> trimesh). Units mm. Drone frame: x nose, y left, z up.

Everything printed is built as a manifold3d solid (watertight by construction) so the repo's solid_check and the print
checks run on exactly what would be sliced. Carbon rods and tubes are plain cylinders between node centres, trimmed to
their socket bottoms.
"""
import numpy as np
import manifold3d as mf
import trimesh

SEG = 32


def _rot_z_to(d):
    """3x3 rotation taking +z to unit vector d"""
    d = np.asarray(d, float); d = d / np.linalg.norm(d)
    z = np.array([0.0, 0.0, 1.0])
    v = np.cross(z, d); s = np.linalg.norm(v); c = float(np.dot(z, d))
    if s < 1e-9:
        return np.eye(3) if c > 0 else np.diag([1.0, -1.0, -1.0])
    vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + vx + vx @ vx * ((1 - c) / s ** 2)


def _affine(R, t):
    M = np.zeros((3, 4)); M[:, :3] = R; M[:, 3] = t
    return M


def cyl(p, q, r, r2=None, seg=SEG):
    """solid cylinder (or cone frustum) from point p to point q"""
    p = np.asarray(p, float); q = np.asarray(q, float)
    L = float(np.linalg.norm(q - p))
    c = mf.Manifold.cylinder(L, r, r if r2 is None else r2, seg)
    return c.transform(_affine(_rot_z_to(q - p), p))


def sphere(c, r, seg=SEG):
    return mf.Manifold.sphere(r, seg).translate(list(map(float, c)))


def box(lo, hi):
    lo = np.asarray(lo, float); hi = np.asarray(hi, float)
    return mf.Manifold.cube(list(hi - lo)).translate(list(lo))


def rbox(lo, hi, r, seg=24):
    """box with all edges rounded to radius r (hull of 8 spheres)"""
    lo = np.asarray(lo, float) + r; hi = np.asarray(hi, float) - r
    pts = [sphere([x, y, z], r, seg) for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]
    return mf.Manifold.batch_hull(pts)


def hull(solids):
    return mf.Manifold.batch_hull(list(solids))


def union(solids):
    solids = [s for s in solids if s is not None and not s.is_empty()]
    if not solids:
        return mf.Manifold()
    return mf.Manifold.batch_boolean(solids, mf.OpType.Add)


def diff(a, cutters):
    cutters = [c for c in cutters if c is not None and not c.is_empty()]
    if not cutters:
        return a
    return a - union(cutters)


def to_trimesh(m):
    mesh = m.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3]
    f = np.asarray(mesh.tri_verts)
    return trimesh.Trimesh(v, f, process=True)


def volume(m):
    return float(m.volume())


def node(center, dirs, bore, depth, wall, r_stop, hub_r=None, extra=None, seg=28, neck_r=None, floor=2.4):
    """moment-free socket node: every socket axis passes through `center` (concurrent axes, so a member's axial force makes
    no moment on the node). dirs: unit vectors from the centre toward each member; bore / depth / wall / r_stop per socket
    (scalars or lists). The socket bottom sits r_stop from the centre, its mouth r_stop + depth. A sphere hub of hub_r ties
    the collars; extra: further solids unioned before the bores are cut (lands, feet, clips)."""
    c = np.asarray(center, float)
    n = len(dirs)
    as_list = lambda v: list(v) if np.ndim(v) else [v] * n
    bore, depth, wall, r_stop = map(as_list, (bore, depth, wall, r_stop))
    collars, bores = [], []
    for d, b, L, w, rs in zip(dirs, bore, depth, wall, r_stop):
        d = np.asarray(d, float); d = d / np.linalg.norm(d)
        ro = b / 2 + w
        if neck_r is None or rs - floor <= 0.5:
            collars.append(cyl(c, c + d * (rs + L), ro, seg=seg))
        else:   # a slim neck from the hub to the socket's floor, then the full collar (the plug under a deep socket is dead weight)
            collars.append(cyl(c + d * (rs - floor), c + d * (rs + L), ro, seg=seg))
            collars.append(cyl(c, c + d * (rs - floor + 0.5), neck_r, seg=seg))
        bores.append(cyl(c + d * rs, c + d * (rs + L + 1.0), b / 2, seg=seg))
    if hub_r is None:
        hub_r = max(b / 2 + w for b, w in zip(bore, wall)) + 1.0
    body = union([sphere(c, hub_r, seg)] + collars + (extra or []))
    return diff(body, bores)


def member_ends(pa, pb, stop_a, stop_b):
    """the carbon's own ends: from the socket bottom at node a to the one at node b"""
    pa = np.asarray(pa, float); pb = np.asarray(pb, float)
    u = (pb - pa) / np.linalg.norm(pb - pa)
    return pa + u * stop_a, pb - u * stop_b


def carbon_mesh(segments, r, r_in=0.0, seg=12):
    """viewing mesh of rods / tubes (solid cylinders even for tubes; mass is computed separately)"""
    return union([cyl(p, q, r, seg=seg) for p, q in segments])


def save(m, path):
    t = to_trimesh(m) if not isinstance(m, trimesh.Trimesh) else m
    t.export(path)
    return t


def seg_point_dist(p, q, x):
    """distance from point(s) x to segment pq"""
    p = np.asarray(p, float); q = np.asarray(q, float); x = np.atleast_2d(np.asarray(x, float))
    d = q - p; t = np.clip(((x - p) @ d) / (d @ d), 0.0, 1.0)
    return np.linalg.norm(x - (p + t[:, None] * d), axis=1)


def seg_to_disc(p, q, centre, R, half_t, n=400):
    """least distance from segment pq to a prop's swept band (a disc of radius R, thickness 2 half_t, axis z)"""
    p = np.asarray(p, float); q = np.asarray(q, float); c = np.asarray(centre, float)
    t = np.linspace(0, 1, n)[:, None]
    pts = p + t * (q - p) - c
    rr = np.hypot(pts[:, 0], pts[:, 1])
    dr = np.maximum(rr - R, 0.0)
    dz = np.maximum(np.abs(pts[:, 2]) - half_t, 0.0)
    return float(np.min(np.hypot(dr, dz)))
