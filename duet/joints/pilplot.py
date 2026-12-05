"""A small plotting layer on PIL for the joint study's figures (the box has no matplotlib): axes with nice ticks, a grid,
lines (solid or dashed), markers, text and a legend. Pixels on a white canvas, data coordinates per axes."""
import math
from PIL import Image, ImageDraw, ImageFont

GREY, DARK = (187, 187, 187), (17, 17, 17)


def font(size=12):
    for p in ("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", "/usr/share/fonts/dejavu/DejaVuSans.ttf"):
        try:
            return ImageFont.truetype(p, size)
        except OSError:
            continue
    return ImageFont.load_default()


def hexrgb(c):
    if isinstance(c, tuple):
        return c
    c = c.lstrip("#")
    return tuple(int(c[k:k + 2], 16) for k in (0, 2, 4))


def nice_ticks(lo, hi, n=6):
    span = max(hi - lo, 1e-9)
    raw = span / n
    mag = 10 ** math.floor(math.log10(raw))
    step = next(m * mag for m in (1, 2, 2.5, 5, 10) if m * mag >= raw)
    t = math.ceil(lo / step) * step
    out = []
    while t <= hi + 1e-9:
        out.append(round(t, 10))
        t += step
    return out, step


def canvas(w, h):
    im = Image.new("RGB", (w, h), (255, 255, 255))
    return im, ImageDraw.Draw(im)


class Axes:
    def __init__(self, dr, box, xlim, ylim, equal=False):
        self.dr, self.box = dr, box
        (x0, x1), (y0, y1) = xlim, ylim
        if equal:                                     # one data unit the same number of pixels both ways
            bw, bh = box[2] - box[0], box[3] - box[1]
            s = max((x1 - x0) / bw, (y1 - y0) / bh)
            cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
            x0, x1 = cx - s * bw / 2, cx + s * bw / 2
            y0, y1 = cy - s * bh / 2, cy + s * bh / 2
        self.xlim, self.ylim = (x0, x1), (y0, y1)

    def px(self, x, y):
        b = self.box
        u = b[0] + (x - self.xlim[0]) / (self.xlim[1] - self.xlim[0]) * (b[2] - b[0])
        v = b[3] - (y - self.ylim[0]) / (self.ylim[1] - self.ylim[0]) * (b[3] - b[1])
        return u, v

    def frame(self, title="", xlabel="", ylabel="", fs=11):
        dr, b, f = self.dr, self.box, font(fs)
        xt, _ = nice_ticks(*self.xlim)
        yt, _ = nice_ticks(*self.ylim)
        for t in xt:
            u, _ = self.px(t, self.ylim[0])
            dr.line([(u, b[1]), (u, b[3])], fill=(232, 232, 232))
            s = f"{t:g}"
            dr.text((u, b[3] + 4), s, fill=(80, 80, 80), font=f, anchor="mt")
        for t in yt:
            _, v = self.px(self.xlim[0], t)
            dr.line([(b[0], v), (b[2], v)], fill=(232, 232, 232))
            dr.text((b[0] - 5, v), f"{t:g}", fill=(80, 80, 80), font=f, anchor="rm")
        dr.rectangle(b, outline=(120, 120, 120))
        if title:
            dr.text(((b[0] + b[2]) / 2, b[1] - 6), title, fill=DARK, font=font(fs + 1), anchor="mb")
        if xlabel:
            dr.text(((b[0] + b[2]) / 2, b[3] + 22), xlabel, fill=(60, 60, 60), font=f, anchor="mt")
        if ylabel:
            tw = int(dr.textlength(ylabel, font=f)) + 4
            im = Image.new("RGBA", (tw, fs + 6), (255, 255, 255, 0))
            ImageDraw.Draw(im).text((2, 1), ylabel, fill=(60, 60, 60, 255), font=f)
            im = im.rotate(90, expand=True)
            dr._image.paste(im, (int(b[0] - 52 - im.size[0] / 2), int((b[1] + b[3]) / 2 - im.size[1] / 2)), im)

    def clip(self, u, v):
        b = self.box
        return b[0] <= u <= b[2] and b[1] <= v <= b[3]

    def _clip_seg(self, u0, v0, u1, v1):
        """Liang-Barsky: the part of a pixel segment inside the box, or None"""
        b = self.box
        du, dv = u1 - u0, v1 - v0
        t0, t1 = 0.0, 1.0
        for p, q in ((-du, u0 - b[0]), (du, b[2] - u0), (-dv, v0 - b[1]), (dv, b[3] - v0)):
            if abs(p) < 1e-12:
                if q < 0:
                    return None
                continue
            t = q / p
            if p < 0:
                t0 = max(t0, t)
            else:
                t1 = min(t1, t)
            if t0 > t1:
                return None
        return u0 + t0 * du, v0 + t0 * dv, u0 + t1 * du, v0 + t1 * dv

    def line(self, xs, ys, color="#888888", width=1, dash=None):
        pts = [self.px(x, y) for x, y in zip(xs, ys)]
        c = hexrgb(color)
        for (u0, v0), (u1, v1) in zip(pts[:-1], pts[1:]):
            cl = self._clip_seg(u0, v0, u1, v1)
            if cl is None:
                continue
            u0, v0, u1, v1 = cl
            if not dash:
                self.dr.line([(u0, v0), (u1, v1)], fill=c, width=width)
                continue
            L = math.hypot(u1 - u0, v1 - v0); n = max(1, int(L / (2 * dash)))
            for k in range(n):
                a, e = k / n, (k + 0.5) / n
                self.dr.line([(u0 + a * (u1 - u0), v0 + a * (v1 - v0)), (u0 + e * (u1 - u0), v0 + e * (v1 - v0))], fill=c, width=width)

    def hline(self, y, color="#888888", width=1, dash=None):
        self.line(self.xlim, (y, y), color, width, dash)

    def marker(self, x, y, color="#1f77b4", size=6, kind="o", fill=True, width=2):
        u, v = self.px(x, y)
        if not self.clip(u, v):
            return
        marker_px(self.dr, u, v, color, size, kind, fill, width)

    def text(self, x, y, s, color=DARK, size=10, dx=5, dy=-4, anchor="ls"):
        u, v = self.px(x, y)
        if not self.clip(u, v):
            return
        self.dr.text((u + dx, v + dy), s, fill=hexrgb(color), font=font(size), anchor=anchor)


def marker_px(dr, u, v, color, size=6, kind="o", fill=True, width=2):
    c = hexrgb(color)
    r = size
    if kind == "o":
        dr.ellipse([u - r, v - r, u + r, v + r], fill=c if fill else None, outline=c, width=1 if fill else width)
    elif kind == "^":
        dr.polygon([(u, v - r), (u - r, v + r * 0.8), (u + r, v + r * 0.8)], fill=c if fill else None, outline=c)
    elif kind == "*":
        pts = []
        for k in range(10):
            rr = r if k % 2 == 0 else r * 0.45
            a = -math.pi / 2 + k * math.pi / 5
            pts.append((u + rr * math.cos(a), v + rr * math.sin(a)))
        dr.polygon(pts, fill=c, outline=c)
    elif kind == "x":
        dr.line([(u - r, v - r), (u + r, v + r)], fill=c, width=width)
        dr.line([(u - r, v + r), (u + r, v - r)], fill=c, width=width)


def legend(dr, x, y, items, size=10):
    """items: (label, color, kind); drawn top-down from (x, y) in pixels, boxed"""
    f = font(size)
    w = max(int(dr.textlength(t, font=f)) for t, _, _ in items) + 34
    h = len(items) * (size + 8) + 8
    dr.rectangle([x, y, x + w, y + h], fill=(255, 255, 255), outline=(200, 200, 200))
    for k, (t, c, kind) in enumerate(items):
        yy = y + 8 + k * (size + 8) + size / 2
        marker_px(dr, x + 14, yy, c, 5, kind)
        dr.text((x + 26, yy), t, fill=(40, 40, 40), font=f, anchor="lm")
