"""Small PIL renderer for the Conquest pictures: shaded triangles, painter's order, orthographic view, 2 x supersampled.
No matplotlib (not installed). Used by side_bumper/bumper.py."""
import math
import numpy as np
from PIL import Image, ImageDraw, ImageFont

FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
FONT_B = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"


def view_matrix(az_deg, el_deg):
    """rotation taking world (x fore, y left, z up) to the view: u right, v up, w toward the viewer"""
    az, el = math.radians(az_deg), math.radians(el_deg)
    d = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])     # toward the viewer
    up = np.array([0, 0, 1.0])
    u = np.cross(up, d); u /= np.linalg.norm(u)
    v = np.cross(d, u)
    return np.array([u, v, d])


def shade(rgb, n_view, light):
    k = 0.38 + 0.62 * max(0.0, float(n_view @ light))
    return tuple(int(min(255, c * k + (255 - c) * 0.04)) for c in rgb)


def render(items, size=(900, 700), az=-55, el=24, scale=None, center=None, bg=(255, 255, 255), ss=2, outline=None, labels=(),
           frame=None):
    """items: list of (trimesh.Trimesh, rgb). labels: list of (world point, text, (dx, dy) offset in px). Returns a PIL image.
    frame: (scale, center) to reuse between views so they line up."""
    Rv = view_matrix(az, el)
    light = np.array([-0.35, 0.55, 0.76]); light /= np.linalg.norm(light)
    tris, cols, depth = [], [], []
    allp = []
    for m, rgb in items:
        V = np.asarray(m.vertices) @ Rv.T
        F = np.asarray(m.faces)
        N = np.asarray(m.face_normals) @ Rv.T
        P = V[F]
        for t, n in zip(P, N):
            if n[2] < -0.02:
                continue                                   # back face
            tris.append(t[:, :2]); depth.append(t[:, 2].mean()); cols.append(shade(rgb, n, light))
        allp.append(V[:, :2])
    allp = np.vstack(allp)
    W, H = size
    if frame is None:
        lo, hi = allp.min(0), allp.max(0)
        c = (lo + hi) / 2 if center is None else center
        s = scale or 0.86 * min(W / (hi[0] - lo[0] + 1e-9), H / (hi[1] - lo[1] + 1e-9))
    else:
        s, c = frame
    img = Image.new("RGB", (W * ss, H * ss), bg)
    dr = ImageDraw.Draw(img)
    order = np.argsort(depth)
    for i in order:
        t = tris[i]
        pts = [((p[0] - c[0]) * s * ss + W * ss / 2, (-(p[1] - c[1])) * s * ss + H * ss / 2) for p in t]
        dr.polygon(pts, fill=cols[i], outline=cols[i])
    img = img.resize((W, H), Image.LANCZOS)
    if labels:
        d2 = ImageDraw.Draw(img)
        f = ImageFont.truetype(FONT, 17)
        for (pw, text, off) in labels:
            q = np.asarray(pw) @ Rv.T
            x = (q[0] - c[0]) * s + W / 2; y = -(q[1] - c[1]) * s + H / 2
            tx, ty = x + off[0], y + off[1]
            d2.line([(x, y), (tx, ty)], fill=(90, 90, 90), width=1)
            d2.ellipse([x - 3, y - 3, x + 3, y + 3], fill=(90, 90, 90))
            bb = d2.textbbox((0, 0), text, font=f)
            ax = tx - (bb[2] - bb[0]) - 4 if off[0] < 0 else tx + 4
            d2.text((ax, ty - (bb[3] - bb[1]) / 2 - 3), text, fill=(30, 30, 30), font=f)
    return img, (s, c)


def title(img, text, sub=None):
    d = ImageDraw.Draw(img)
    d.text((18, 12), text, fill=(20, 20, 20), font=ImageFont.truetype(FONT_B, 22))
    if sub:
        d.text((18, 40), sub, fill=(90, 90, 90), font=ImageFont.truetype(FONT, 16))
    return img
