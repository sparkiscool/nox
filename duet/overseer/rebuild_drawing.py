"""Overseer rebuild: top and side line drawings, old frame against new, from each build's frame file (C geometry).

3.0 x 1.5 carbon thin red, 6 x 4 thick purple, drawn PCTG bars orange; nodes grey dots; the four prop discs (swept 1045, their
12 mm bands) blue; the L2 green, with its base plane (the field is the whole side ahead of it, 3 deg past it in the negative mode).

    python3 -m duet.overseer.rebuild_drawing --old <frame.json> --new <frame.json> [--alt <frame.json> --alt-label ...] --png <out>
"""
import argparse, json, math

import numpy as np
from PIL import Image, ImageDraw

RED, PURPLE, ORANGE, GREY, BLUE, GREEN = (214, 48, 49), (120, 40, 140), (230, 140, 20), (120, 120, 120), (60, 110, 200), (20, 150, 60)


def load(path):
    d = json.load(open(path))
    X = np.array(d["nodes"], float); nn = d["node_names"]; S = d["sections"]
    mem = []
    for m in d["members"]:
        s = S[m["section"]]
        kind = "bar" if str(s.get("material", "")).startswith("pctg") else ("tube" if s["d_out"] > 4 else "rod")
        mem.append((X[m["i"]], X[m["j"]], kind))
    discs = [p["disc"] for p in d.get("protected", []) if p.get("disc")]
    used = sorted({m["i"] for m in d["members"]} | {m["j"] for m in d["members"]})
    return dict(X=X[used], mem=mem, discs=discs,
                n_rod=sum(1 for *_, k in mem if k == "rod"), n_tube=sum(1 for *_, k in mem if k == "tube"),
                n_bar=sum(1 for *_, k in mem if k == "bar"))


def panel(dr, ox, oy, w, h, f, view, title, l2):
    sc = 0.62
    cx, cy = ox + w / 2, oy + h / 2 + (0 if view == "top" else 10)
    P = (lambda p: (cx + p[0] * sc, cy - p[1] * sc)) if view == "top" else (lambda p: (cx + p[0] * sc, cy - p[2] * sc))
    dr.rectangle([ox, oy, ox + w, oy + h], outline=(200, 200, 200))
    dr.text((ox + 8, oy + 6), title, fill=(0, 0, 0))
    for q in f["discs"]:
        c = np.asarray(q["centre"], float); r = q["r_mm"]
        if view == "top":
            a, b = P(c - [r, -r, 0]), P(c + [r, -r, 0])
            dr.ellipse([a[0], a[1], b[0], b[1]], outline=BLUE)
            r2 = r + 12; a, b = P(c - [r2, -r2, 0]), P(c + [r2, -r2, 0])
            dr.ellipse([a[0], a[1], b[0], b[1]], outline=(170, 195, 235))
        else:
            hh = q.get("half_h_mm", 7.0)
            a, b = P(c + [-r, 0, hh]), P(c + [r, 0, -hh])
            dr.rectangle([a[0], a[1], b[0], b[1]], outline=BLUE)
    if l2 is not None:
        base, ax = l2
        u = np.array([ax[2], 0.0, -ax[0]]) if view == "side" else np.array([0.0, 1.0, 0.0])
        if view == "side":
            u = np.array([-ax[2], 0.0, ax[0]])        # in the x-z plane, square to the axis
            a, b = P(base - 260 * u), P(base + 260 * u)
            dr.line([a, b], fill=GREEN, width=1)
            t = P(base + 70 * ax); dr.line([P(base), t], fill=GREEN, width=2)
            dr.text((P(base + 120 * u)[0] + 4, P(base + 120 * u)[1]), "L2 base plane", fill=GREEN)
        else:
            a, b = P(base + [0, -260, 0]), P(base + [0, 260, 0])
            dr.line([a, b], fill=GREEN, width=1)
            dr.line([P(base), P(base + 70 * ax)], fill=GREEN, width=2)
        a = P(base); dr.ellipse([a[0] - 4, a[1] - 4, a[0] + 4, a[1] + 4], fill=GREEN)
    order = {"rod": 0, "bar": 1, "tube": 2}
    for p, q, k in sorted(f["mem"], key=lambda t: order[t[2]]):
        col, wd = {"rod": (RED, 1), "tube": (PURPLE, 3), "bar": (ORANGE, 4)}[k]
        dr.line([P(p), P(q)], fill=col, width=wd)
    for p in f["X"]:
        a = P(p); dr.ellipse([a[0] - 2, a[1] - 2, a[0] + 2, a[1] + 2], fill=GREY)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--old", required=True); ap.add_argument("--new", required=True)
    ap.add_argument("--old-label", default="before"); ap.add_argument("--new-label", default="after")
    ap.add_argument("--alt"); ap.add_argument("--alt-label", default="alternative")
    ap.add_argument("--l2", default="291.85,0,-20"); ap.add_argument("--tilt", type=float, default=15.0)
    ap.add_argument("--png", required=True)
    a = ap.parse_args(argv)
    cols = [(a.old, a.old_label), (a.new, a.new_label)] + ([(a.alt, a.alt_label)] if a.alt else [])
    w, h = 470, 400
    img = Image.new("RGB", (w * len(cols) + 20, 2 * h + 70), (255, 255, 255)); dr = ImageDraw.Draw(img)
    base = np.array([float(x) for x in a.l2.split(",")]); t = math.radians(a.tilt)
    l2 = (base, np.array([math.cos(t), 0.0, -math.sin(t)]))
    for i, (path, lab) in enumerate(cols):
        f = load(path)
        lab2 = f"{lab}: {f['n_rod']} x 3.0 x 1.5, {f['n_tube']} x 6 x 4, {f['n_bar']} printed bars"
        panel(dr, 10 + i * w, 10, w - 10, h - 10, f, "top", f"TOP  {lab2}", l2)
        panel(dr, 10 + i * w, 10 + h, w - 10, h - 10, f, "side", f"SIDE (from -y)  {lab}", l2)
    y = 2 * h + 22; x = 14
    for col, wd, s in ((RED, 1, "3.0 x 1.5 carbon"), (PURPLE, 3, "6 x 4 carbon"), (ORANGE, 4, "printed PCTG bar"),
                       (BLUE, 1, "prop disc (light: +12 band)"), (GREEN, 2, "L2 axis and base plane")):
        dr.line([(x, y + 6), (x + 26, y + 6)], fill=col, width=wd); dr.text((x + 32, y), s, fill=(0, 0, 0)); x += 40 + 7 * len(s)
    dr.text((14, y + 22), "nose to the right (+x); C geometry from each build's frame file", fill=(90, 90, 90))
    img.save(a.png)
    print("wrote", a.png)


if __name__ == "__main__":
    main()
