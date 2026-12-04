"""Pictures for the v2 bumpers without matplotlib (not installed): flat-shaded painter's-order views and filled sections, PIL.

sheet(stl, out, title, lines): one print file: three views as printed (z up = the bed's normal) and a section through the
axis; faces that overhang more than 45 deg off the bed are red (they need supports), bed faces blue.
"""
import numpy as np
import trimesh
from PIL import Image, ImageDraw, ImageFont

BG = (255, 255, 255)
INK = (30, 30, 30)
COL = dict(tpu=(64, 140, 200), pctg=(200, 200, 196), steel=(90, 90, 96), node=(232, 168, 70), red=(220, 60, 50), bed=(70, 110, 230),
           zone=(28, 84, 150), foam=(120, 190, 120), cap=(150, 200, 235))


def font(size=14):
    for p in ("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", "/usr/share/fonts/dejavu/DejaVuSans.ttf"):
        try:
            return ImageFont.truetype(p, size)
        except OSError:
            pass
    return ImageFont.load_default()


def basis(view):
    d = np.asarray(view, float); d /= np.linalg.norm(d)
    up = np.array([0.0, 0.0, 1.0]) if abs(d[2]) < 0.99 else np.array([0.0, 1.0, 0.0])
    r = np.cross(up, d); r /= np.linalg.norm(r)
    return d, r, np.cross(d, r)


def draw_meshes(img, box, items, view, scale=None, centre=None, overhang=False):
    """items: [(trimesh, rgb)]; box: (x0, y0, x1, y1) in the image; returns the scale used (px per mm)"""
    d, r, u = basis(view)
    allv = np.vstack([m.vertices for m, _ in items])
    c = allv.mean(0) if centre is None else np.asarray(centre, float)
    if centre is None:
        c = (allv.min(0) + allv.max(0)) / 2
    a, b = (allv - c) @ r, (allv - c) @ u
    w, h = box[2] - box[0], box[3] - box[1]
    s = scale or 0.9 * min(w / max(np.ptp(a), 1e-6), h / max(np.ptp(b), 1e-6))
    X0, Y0 = (box[0] + box[2]) / 2, (box[1] + box[3]) / 2
    lit = d + 0.6 * u + 0.35 * r; lit /= np.linalg.norm(lit)          # a light over the eye's shoulder
    polys = []
    zbed = allv[:, 2].min()
    for m, col in items:
        V = m.vertices - c
        P = np.c_[X0 + V @ r * s, Y0 - V @ u * s]
        Z = V @ d
        n = m.face_normals
        vis = n @ d > -1e-9
        sh = 0.4 + 0.6 * np.clip(n @ lit, 0, 1)
        for k in np.where(vis)[0]:
            f = m.faces[k]
            cc = col
            if overhang:
                zf = m.vertices[f, 2].mean()
                if n[k, 2] < -0.7072 and zf > zbed + 0.05:
                    cc = COL["red"]
                elif n[k, 2] < -0.999 and zf <= zbed + 0.05:
                    cc = COL["bed"]
            polys.append((Z[f].mean(), [tuple(p) for p in P[f]], tuple(int(q * sh[k]) for q in cc)))
    dr = ImageDraw.Draw(img)
    for _, p, cc in sorted(polys, key=lambda t: t[0]):
        dr.polygon(p, fill=cc)
    return s


def draw_section(img, box, items, scale=None, origin=None, normal=(0, 1, 0), hatch=True, axis_line=True, axes=None):
    """filled section of each mesh in the plane through origin with this normal, drawn in that plane's (x, z), or (y, z)
    when the plane is x = const"""
    origin = np.zeros(3) if origin is None else np.asarray(origin, float)
    axes = axes or ([1, 2] if abs(normal[0]) > 0.9 else [0, 2])
    loops = []
    for m, col in items:
        sec = m.section(plane_origin=origin, plane_normal=normal)
        if sec is None:
            continue
        for e in sec.discrete:
            loops.append((np.asarray(e)[:, axes], col))
    if not loops:
        return scale
    allp = np.vstack([l for l, _ in loops])
    lo, hi = allp.min(0), allp.max(0)
    w, h = box[2] - box[0], box[3] - box[1]
    s = scale or 0.9 * min(w / max(hi[0] - lo[0], 1e-6), h / max(hi[1] - lo[1], 1e-6))
    cx, cz = (lo + hi) / 2
    X0, Y0 = (box[0] + box[2]) / 2, (box[1] + box[3]) / 2
    # even-odd fill per colour on its own layer
    for col in dict.fromkeys(c for _, c in loops):
        lay = Image.new("L", img.size, 0); dl = ImageDraw.Draw(lay)
        for l, cc in loops:
            if cc != col:
                continue
            pts = [(X0 + (x - cx) * s, Y0 - (z - cz) * s) for x, z in l]
            m_ = Image.new("L", img.size, 0); ImageDraw.Draw(m_).polygon(pts, fill=255)
            lay = Image.fromarray(np.bitwise_xor(np.asarray(lay), np.asarray(m_)))
        img.paste(Image.new("RGB", img.size, col), (0, 0), lay)
    dr = ImageDraw.Draw(img)
    for l, cc in loops:
        pts = [(X0 + (x - cx) * s, Y0 - (z - cz) * s) for x, z in l]
        dr.line(pts + [pts[0]], fill=INK, width=1)
    if axis_line:
        x = X0 + (origin[axes[0]] * 0 - cx) * s
        for y in range(int(box[1]), int(box[3]), 8):
            dr.line([(x, y), (x, y + 4)], fill=(150, 150, 150))
    return s


def text(img, xy, lines, size=14, fill=INK):
    dr = ImageDraw.Draw(img); f = font(size)
    y = xy[1]
    for ln in lines:
        dr.text((xy[0], y), ln, fill=fill, font=f)
        y += size + 4
    return y


def sheet(stl, out, title, lines, col=COL["tpu"], extra=None):
    """one print file: iso, side, from below, section (through the axis, both screws for the Overseer)"""
    m = trimesh.load(stl, force="mesh")
    W, H = 1200, 820
    img = Image.new("RGB", (W, H), BG)
    text(img, (24, 16), [title], size=22)
    text(img, (24, 52), lines, size=14)
    top = 60 + 18 * len(lines) + 10
    cell = (W - 48) // 4
    views = [((1, -1.3, 0.9), "as printed"), ((0, -1, 0.0001), "side"), ((0.0001, -0.3, -1), "from below (bed face)")]
    sc = None
    for i, (v, nm) in enumerate(views):
        bx = (24 + i * cell, top + 24, 24 + (i + 1) * cell - 12, H - 40)
        s = draw_meshes(img, bx, [(m, col)] + (extra or []), v, scale=sc, overhang=True)
        sc = sc or s
        text(img, (bx[0], top), [nm], size=14)
    bx = (24 + 3 * cell, top + 24, W - 24, H - 40)
    draw_section(img, bx, [(m, col)] + (extra or []), scale=sc)
    text(img, (bx[0], top), ["section through the axis"], size=14)
    text(img, (24, H - 30), ["red: overhang past 45 deg (none wanted); blue: on the bed; 10 mm = %.0f px" % (10 * sc)], size=12,
         fill=(110, 110, 110))
    img.save(out)
    return out
