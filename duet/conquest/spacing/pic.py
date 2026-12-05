"""spacing.png: loss vs tip gap with the published points, and the top view at the pick (PIL and numpy only)."""
import math
from PIL import Image, ImageDraw, ImageFont

FD = "/usr/share/fonts/truetype/dejavu/"


def font(s, bold=False):
    try:
        return ImageFont.truetype(FD + ("DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf"), s)
    except OSError:
        return ImageFont.load_default()


C_X, C_H, C_N, C_OLD, C_BAND, C_PT = (30, 90, 200), (200, 110, 20), (40, 150, 90), (150, 150, 150), (205, 220, 245), (200, 30, 40)


def draw(out, path):
    W, H = 1500, 720
    im = Image.new("RGB", (W, H), "white")
    d = ImageDraw.Draw(im)
    f, fs, fb = font(17), font(14), font(20, True)
    D = 254.0
    # ---------------- chart
    x0, y0, x1, y1 = 90, 60, 930, 640
    gmax, lmax = 250.0, 10.0
    X = lambda mm: x0 + (x1 - x0) * mm / gmax
    Y = lambda pct: y1 - (y1 - y0) * min(pct, lmax) / lmax
    d.text((x0, 18), "Interaction loss per prop (thrust at equal power, E) vs tip to tip gap", fill="black", font=fb)
    curve = out["curve"]
    band = [(X(r["gap_mm"]), Y(r["X_loss_pct"]["high"])) for r in curve if r["gap_mm"] <= gmax]
    band += [(X(r["gap_mm"]), Y(r["X_loss_pct"]["low"])) for r in reversed(curve) if r["gap_mm"] <= gmax]
    d.polygon(band, fill=C_BAND)
    for v in range(0, 11, 1):
        d.line([(x0, Y(v)), (x1, Y(v))], fill=(232, 232, 232))
        d.text((x0 - 40, Y(v) - 9), f"{v} %", fill="black", font=fs)
    for mm in range(0, 251, 25):
        d.line([(X(mm), y0), (X(mm), y1)], fill=(232, 232, 232))
        d.text((X(mm) - 12, y1 + 8), f"{mm}", fill="black", font=fs)
    d.text(((x0 + x1) / 2 - 140, y1 + 30), "tip to tip gap, mm (1045, D 254)", fill="black", font=f)
    d.rectangle([x0, y0, x1, y1], outline="black")

    def line(key, sub, col, width=3, dash=False):
        pts = [(X(r["gap_mm"]), Y(r[key][sub] if sub else r[key])) for r in curve if r["gap_mm"] <= gmax]
        for i in range(len(pts) - 1):
            if dash and i % 2:
                continue
            d.line([pts[i], pts[i + 1]], fill=col, width=width)

    line("X_loss_pct", "central", C_X, 4)
    line("H_loss_pct", "central", C_H, 3, dash=True)
    line("per_neighbour_pct", "central", C_N, 2)
    line("aero_py_X_loss_pct", None, C_OLD, 3)
    d.line([(x0, Y(1.0)), (x1, Y(1.0))], fill=(0, 0, 0), width=1)
    d.text((x1 - 120, Y(1.0) - 20), "1 % target", fill="black", font=fs)
    pk = out["pick"]
    d.line([(X(pk["gap_mm"]), y0), (X(pk["gap_mm"]), y1)], fill=C_X, width=2)
    d.text((X(pk["gap_mm"]) + 6, y0 + 6), f"pick {pk['gap_mm']:.0f} mm", fill=C_X, font=f)
    ho = out["hover_optimum_central"]
    d.line([(X(ho["gap_mm"]), y0 + 40), (X(ho["gap_mm"]), y1)], fill=(120, 120, 120), width=1)
    d.text((X(ho["gap_mm"]) + 4, y0 + 40), f"best hover {ho['gap_mm']:.0f}", fill=(90, 90, 90), font=fs)
    for p in out["points"]:
        px, py = X(p["gap_mm_at_1045"]), Y(p["per_neighbour_eq_pct"])
        d.ellipse([px - 6, py - 6, px + 6, py + 6], outline=C_PT, width=3)
        d.text((px + 8, py - 8 + (16 if p["key"] == "S3b" else 0)), p["key"], fill=C_PT, font=fs)
    # legend
    lx, ly = 560, 90
    items = [(C_X, "4 props, square X (central fit)"), (C_BAND, "X low to high band"), (C_H, "H, side gap (0.5 D fore-aft)"),
             (C_N, "one neighbour (fit)"), (C_PT, "published, per neighbour (NOTES S1-S5)"), (C_OLD, "old aero.py X")]
    d.rectangle([lx - 10, ly - 10, lx + 360, ly + 26 * len(items)], fill="white", outline=(180, 180, 180))
    for i, (c, t) in enumerate(items):
        yy = ly + 26 * i
        if c == C_PT:
            d.ellipse([lx + 10, yy + 2, lx + 22, yy + 14], outline=c, width=3)
        else:
            d.rectangle([lx, yy + 4, lx + 30, yy + 12], fill=c)
        d.text((lx + 40, yy - 2), t, fill="black", font=fs)
    # ---------------- top view at the pick
    gx0, gy0, gx1, gy1 = 990, 60, 1470, 640
    s = D * (1 + pk["gap_D"])
    span = pk["span_mm"]
    sc = (gx1 - gx0 - 40) / span
    cx, cy = (gx0 + gx1) / 2, (gy0 + gy1) / 2 + 10
    d.text((gx0, 18), f"Top view at the pick (to scale)", fill="black", font=fb)
    for sx in (-1, 1):
        for sy in (-1, 1):
            px, py = cx + sx * s / 2 * sc, cy + sy * s / 2 * sc
            r = D / 2 * sc
            d.ellipse([px - r, py - r, px + r, py + r], outline=C_X, width=3, fill=(235, 242, 255))
            d.ellipse([px - 9, py - 9, px + 9, py + 9], fill=(60, 60, 60))
    # gap dimension between the two top props
    ytop = cy - s / 2 * sc
    xa, xb = cx - (s / 2 - D / 2) * sc, cx + (s / 2 - D / 2) * sc
    d.line([(xa, ytop), (xb, ytop)], fill=C_PT, width=2)
    d.text((cx - 30, ytop - 26), f"{pk['gap_mm']:.0f} mm", fill=C_PT, font=f)
    # span dimension
    yb = cy + span / 2 * sc + 14
    d.line([(cx - span / 2 * sc, yb), (cx + span / 2 * sc, yb)], fill="black", width=2)
    d.text((cx - 70, yb + 6), f"span {span:.0f} x {span:.0f} mm", fill="black", font=f)
    d.text((cx - 95, cy - 10), f"centres {s:.0f} mm apart", fill="black", font=fs)
    lp = pk["loss_pct"]
    d.text((gx0, gy1 + 34), f"loss {lp['central']:.2f} % (band {lp['low']:.2f} to {lp['high']:.2f})", fill="black", font=fs)
    im.save(path)
