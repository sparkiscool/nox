"""Flat-shaded picture of a mesh as a small PNG data URI (no matplotlib): painter's order, one grey per face from its normal.

    from duet.viewer.render_png import mesh_png
    uri = mesh_png("part.stl", view=(1, -1.3, 0.9), px=260, scale=None)   # scale: px per mm, shared across a pair
"""
import base64, io
import numpy as np
import trimesh
from PIL import Image, ImageDraw


def _basis(view):
    d = np.asarray(view, float); d /= np.linalg.norm(d)              # from the part toward the eye
    up = np.array([0.0, 0.0, 1.0])
    r = np.cross(up, d); r /= np.linalg.norm(r)
    u = np.cross(d, r)
    return d, r, u


def extent(path, view=(1, -1.3, 0.9)):
    m = trimesh.load(path, force="mesh")
    d, r, u = _basis(view)
    P = m.vertices - m.bounds.mean(0)
    a, b = P @ r, P @ u
    return float(max(np.ptp(a), np.ptp(b)))


def mesh_png(path, view=(1, -1.3, 0.9), px=260, scale=None, fill=(64, 140, 200), bg=None):
    m = trimesh.load(path, force="mesh")
    d, r, u = _basis(view)
    P = m.vertices - m.bounds.mean(0)
    a, b, z = P @ r, P @ u, P @ d
    ss = 2                                                          # draw at 2x, then shrink: smooth edges
    W = px * ss
    s = (scale or (0.9 * px / max(np.ptp(a), np.ptp(b), 1e-6))) * ss
    X = W / 2 + a * s; Y = W / 2 - b * s
    F = m.faces
    n = m.face_normals
    lit = np.array([0.35, -0.45, 0.82]); lit /= np.linalg.norm(lit)
    sh = 0.35 + 0.65 * np.clip(n @ lit, 0, 1)
    vis = (n @ d) > -0.05
    order = np.argsort(z[F].mean(1))                                 # far first
    img = Image.new("RGBA", (W, W), bg or (0, 0, 0, 0))
    dr = ImageDraw.Draw(img)
    for i in order:
        if not vis[i]:
            continue
        c = tuple(int(min(255, k * sh[i] + 30 * (1 - sh[i]))) for k in fill) + (255,)
        f = F[i]
        dr.polygon([(X[f[0]], Y[f[0]]), (X[f[1]], Y[f[1]]), (X[f[2]], Y[f[2]])], fill=c, outline=c)
    img = img.resize((px, px), Image.LANCZOS)
    buf = io.BytesIO(); img.save(buf, "PNG", optimize=True)
    return "data:image/png;base64," + base64.b64encode(buf.getvalue()).decode()
