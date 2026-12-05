"""Pictures for the v3 shape and infill study (PIL, no matplotlib): duet/bumpers/runs/v3/*.png.

crush_chart  per drone, foot and top: force against crush along the load at the worst case's angle for the finalists and
             today's pick, each frame's failure force drawn across (E laws, F caps)
field_chart  per part: the whole field, every shape (rows) x every pattern (columns) at its best density, coloured by the
             worst case against today's pick (E)
sections     per part: the finalists cut through the axis (C)
"""
import json, math, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(os.path.dirname(HERE)))
import numpy as np  # noqa: E402
import trimesh  # noqa: E402
from PIL import Image, ImageDraw  # noqa: E402

from duet.bumpers import v2pics as P, v3 as V3  # noqa: E402

OUT = os.path.join(HERE, "runs", "v3")
LINE = [(30, 30, 30), (220, 90, 40), (40, 120, 200), (60, 160, 80), (150, 80, 180), (200, 160, 40), (100, 100, 100)]
NICE = dict(B="foot", T="top")


def _axes(dr, box, xmax, ymax, xlab, ylab, f):
    x0, y0, x1, y1 = box
    dr.rectangle(box, outline=(160, 160, 160))
    for k in range(0, int(xmax) + 1, 2 if xmax <= 16 else 4):
        x = x0 + (x1 - x0) * k / xmax
        dr.line([(x, y1), (x, y1 + 4)], fill=(120, 120, 120)); dr.text((x - 6, y1 + 6), str(k), fill=P.INK, font=f)
    st = 250 if ymax <= 2000 else 500
    for k in range(0, int(ymax) + 1, st):
        y = y1 - (y1 - y0) * k / ymax
        dr.line([(x0 - 4, y), (x0, y)], fill=(120, 120, 120)); dr.text((x0 - 44, y - 7), str(k), fill=P.INK, font=f)
        dr.line([(x0, y), (x1, y)], fill=(238, 238, 238))
    dr.text(((x0 + x1) / 2 - 60, y1 + 24), xlab, fill=P.INK, font=f)
    dr.text((x0 - 44, y0 - 22), ylab, fill=P.INK, font=f)


def crush_chart(drone, parts, out):
    """parts: {role: dict(cands=[(label, spec)], caps=[(label, N)], th=deg)}"""
    W, Hh = 1240, 470
    img = Image.new("RGB", (W, Hh * len(parts) + 50), P.BG)
    dr = ImageDraw.Draw(img); f = P.font(13); fb = P.font(16)
    dr.text((16, 12), f"{drone.capitalize()}: force against crush along the load (E), the frame's failure force across (F)", fill=P.INK, font=fb)
    for j, (role, d) in enumerate(parts.items()):
        y0 = 50 + j * Hh
        box = (70, y0 + 40, 640, y0 + Hh - 60)
        curves = [(lab, V3.with_stop(V3.law_full(s, d["th"]))) for lab, s in d["cands"]]
        xmax = max(c[-2][0] for _, c in curves) + 1.0
        ymax = max(max(v for _, v in d["caps"]) * 1.15, 600)
        dr.text((70, y0 + 10), f"{NICE[role]}, load {d['th']:.0f} deg off the axis (the worst case's angle)", fill=P.INK, font=fb)
        _axes(dr, box, xmax, ymax, "crush along the load, mm", "N", f)
        X = lambda w: box[0] + (box[2] - box[0]) * min(w, xmax) / xmax
        Y = lambda F: box[3] - (box[3] - box[1]) * min(F, ymax) / ymax
        for k, (lab, v) in enumerate(d["caps"]):
            dr.line([(box[0], Y(v)), (box[2], Y(v))], fill=(200, 40, 40), width=1)
            dr.text((box[0] + 6, Y(v) - 15), f"{lab} {v:.0f} N", fill=(200, 40, 40), font=f)
        for k, (lab, c) in enumerate(curves):
            pts = [(X(0), Y(0))] + [(X(w), Y(F)) for w, F in c if w <= xmax]
            dr.line(pts, fill=LINE[k % len(LINE)], width=3 if k == 0 else 2)
            yy = y0 + 50 + 22 * k
            dr.line([(660, yy + 8), (690, yy + 8)], fill=LINE[k % len(LINE)], width=3)
            dr.text((698, yy), lab[:78], fill=P.INK, font=f)
    img = img.convert("P", palette=Image.ADAPTIVE, colors=64)
    img.save(out, optimize=True)
    return out


def _col(v):
    """worst case against today: 0.5 red, 1.0 white-grey, 1.5 and over green"""
    if v is None:
        return (245, 245, 245)
    t = max(-1.0, min(1.0, (v - 1.0) / 0.5))
    if t < 0:
        return (255, int(255 + 120 * t), int(255 + 140 * t))
    return (int(255 - 150 * t), int(255 - 60 * t), int(255 - 150 * t))


def field_chart(screens, out):
    """screens: [(title, screen json)]: one grid per part"""
    pats = [p for p, q in V3.PATTERNS.items() if q["tier"] in (1, 2, 3)]
    cw, rh, lw = 62, 19, 190
    blocks = []
    for title, R in screens:
        best = {}
        for r in R["rows"]:
            k = (r["shape"], r["pattern"])
            if r["shape"] == "today":
                continue
            if k not in best or r["worst_ratio"] > best[k]["worst_ratio"]:
                best[k] = r
        shapes = []
        for r in R["rows"]:
            if r["shape"] != "today" and r["shape"] not in shapes:
                shapes.append(r["shape"])
        blocks.append((title, shapes, best))
    H = 60 + sum(60 + rh * len(s) for _, s, _ in blocks)
    img = Image.new("RGB", (lw + cw * len(pats) + 30, H), P.BG)
    dr = ImageDraw.Draw(img); f = P.font(11); fb = P.font(15)
    dr.text((12, 10), "The field: each shape x each Bambu pattern at its best density; the number is the worst case's energy below the", fill=P.INK, font=fb)
    dr.text((12, 30), "frame's failure force against today's pick (1.00 = today; green better, red worse; E laws, F caps)", fill=P.INK, font=fb)
    y = 60
    for title, shapes, best in blocks:
        dr.text((12, y + 4), title, fill=P.INK, font=fb)
        for i, p in enumerate(pats):
            dr.text((lw + cw * i + 2, y + 26), V3.PATTERNS[p]["bambu"].split(" (")[0][:10], fill=P.INK, font=f)
        y += 44
        for sh in shapes:
            dr.text((12, y + 3), sh[:30], fill=P.INK, font=f)
            for i, p in enumerate(pats):
                r = best.get((sh, p))
                if r is None and any(k[0] == sh for k in best):
                    r = next((v for k, v in best.items() if k[0] == sh), None) if sh.startswith(("curved", "bellows")) else None
                v = r["worst_ratio"] if r else None
                x = lw + cw * i
                dr.rectangle((x, y, x + cw - 2, y + rh - 2), fill=_col(v))
                if r:
                    dr.text((x + 4, y + 3), f"{v:.2f} {round(100 * r['rho'])}%" if r["rho"] <= 1 else f"{v:.2f}", fill=P.INK, font=f)
            y += rh
        y += 16
    img = img.convert("P", palette=Image.ADAPTIVE, colors=64)
    img.save(out, optimize=True)
    return out


def sections(items, out, title):
    """items: [(label, spec)]: each cut through its axis, one scale"""
    ncol = len(items); cw = 230
    img = Image.new("RGB", (30 + cw * ncol, 300), P.BG)
    P.text(img, (14, 10), [title], size=15)
    meshes = []
    for lab, s in items:
        if s.get("kind3") == "spring":
            meshes.append(None); continue
        b, z = V3.solid(s)
        tm = lambda m: trimesh.Trimesh(*[np.asarray(a) for a in (m.to_mesh().vert_properties[:, :3], m.to_mesh().tri_verts)], process=False)
        it = [(tm(b), P.COL["tpu"]), (tm(z), P.COL["zone"])]
        if s.get("cap"):
            up = b.trim_by_plane((0.0, 0.0, 1.0), V3.top(s) - s["cap"])
            it.append((tm(up), P.COL["cap"]))
        meshes.append(it)
    ext = max(np.ptp(np.vstack([m.vertices for m, _ in it]), axis=0)[[0, 2]].max() for it in meshes if it)
    sc = 0.85 * (cw - 20) / ext
    for j, ((lab, s), it) in enumerate(zip(items, meshes)):
        x0 = 14 + j * cw
        if it:
            P.draw_section(img, (x0, 40, x0 + cw - 12, 220), it, scale=sc, axis_line=False)
        P.text(img, (x0, 228), [w for w in _wrap(lab, 30)][:3], size=12)
    img = img.convert("P", palette=Image.ADAPTIVE, colors=64)
    img.save(out, optimize=True)
    return out


def _wrap(s, n):
    out, ln = [], ""
    for w in s.split():
        if len(ln) + len(w) + 1 > n:
            out.append(ln); ln = w
        else:
            ln = (ln + " " + w).strip()
    return out + [ln]
