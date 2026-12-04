"""The L2 guard's pictures (4 Dec): the L2's field before and after (duet/tests/l2_members.py, same style), the nose from the side
before and after, and the field of guard layouts tested (duet/tests/l2_guard_field.py). PIL only.

    python3 duet/tests/l2_guard_figs.py --before <asm> <frame> --after <asm> <frame> --field duet/results/overseer_l2_guard_field.json
        --out duet/results
writes overseer_l2_field_row29.png / _row30.png (+ .json), overseer_l2_guard_side.png, overseer_l2_guard_layouts.png
"""
import argparse, json, os, sys
import numpy as np, trimesh
from PIL import Image, ImageDraw
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import l2_members as LM, l2_field as LF   # noqa: E402

INK, INK2, GRID = (25, 25, 25), (102, 102, 102), (225, 225, 225)
FAM = [("A", "A: one apex, five rods", (37, 125, 224)), ("B2", "B2: one apex, four rods, straight rim", (244, 114, 48)),
       ("B", "B: four rods, B7 back 30", (0, 184, 148)), ("C", "C: ridge, two apexes", (242, 166, 0)),
       ("W", "W: four rods, window under", (238, 127, 172)), ("D", "D: no nose, ring open", (0, 138, 23)),
       ("E", "E: flat front, no apex", (106, 76, 226))]


def side(asm, frm, title, W=560, H=420):
    A = json.load(open(asm)); F = json.load(open(frm)); P, mem = LM.frame_members(F)
    O, _, _, fr = LM.rays(A, 4.0); a = fr[0]
    x0, x1, z0, z1 = 95.0, 395.0, -175.0, 70.0; s = min((W - 20) / (x1 - x0), (H - 60) / (z1 - z0))
    im = Image.new("RGB", (W, H), "white"); d = ImageDraw.Draw(im)
    X = lambda x, z: (10 + (x - x0) * s, 45 + (z1 - z) * s)
    # the L2's field: ahead of its base plane through the optical centre (side view), and the -3 deg edge dashed
    t = np.array([a[2], -a[0]]) if a[2] < 0 else np.array([-a[2], a[0]])        # in-plane direction in x-z (up)
    t = t / np.linalg.norm(t); o = np.array([O[0], O[2]]); big = 1000
    poly = [o + big * t, o - big * t, o - big * t + big * np.array([a[0], a[2]]), o + big * t + big * np.array([a[0], a[2]])]
    ov = Image.new("RGBA", (W, H), (0, 0, 0, 0)); do = ImageDraw.Draw(ov)
    do.polygon([X(*q) for q in poly], fill=(37, 125, 224, 28)); im.paste(ov, (0, 0), ov); d = ImageDraw.Draw(im)
    d.line([X(*(o - 400 * t)), X(*(o + 400 * t))], fill=(37, 125, 224), width=1)
    c3, s3 = np.cos(np.radians(3)), np.sin(np.radians(3))
    for sg in (1, -1):
        u = sg * t * c3 - np.array([a[0], a[2]]) * s3
        for k in range(0, 40, 2):
            d.line([X(*(o + u * k * 10)), X(*(o + u * (k + 1) * 10))], fill=(37, 125, 224), width=1)
    # front prop discs (edge on) and the L2
    for pr in A["props"]:
        c = pr["centre"]
        if c[0] > 0 and c[1] > 0:
            d.rectangle([X(c[0] - pr["r_mm"], c[2] + pr["half_t_mm"]), X(c[0] + pr["r_mm"], c[2] - pr["half_t_mm"])], fill=(232, 232, 232),
                        outline=(190, 190, 190))
            d.text(X(c[0] - 60, c[2] + 20), "front props (swept)", fill=INK2, font=LM._font(12))
    for p in A["parts"]:
        if p["name"] == "Unitree L2":
            m = trimesh.load(LF.resolve(p["mesh"], asm), force="mesh")
            if p.get("pose"):
                m.apply_transform(np.asarray(p["pose"], float))
            v = m.vertices[:, [0, 2]]
            from scipy.spatial import ConvexHull
            h = ConvexHull(v); d.polygon([X(*v[i]) for i in h.vertices], fill=(60, 60, 60))
            d.text(X(v[:, 0].mean() - 8, v[:, 1].max() + 14), "L2", fill=INK, font=LM._font(13))
    d.ellipse([X(*o)[0] - 3, X(*o)[1] - 3, X(*o)[0] + 3, X(*o)[1] + 3], fill=(255, 255, 255))
    # carbon: nose rods blue, the rest grey; nodes
    for m in mem:
        pa, pb = P[m["a"]], P[m["b"]]
        if max(pa[0], pb[0]) < x0 - 40:
            continue
        nose = "NA" in (m["a"], m["b"])
        col = (37, 125, 224) if nose else (150, 150, 150)
        d.line([X(pa[0], pa[2]), X(pb[0], pb[2])], fill=col, width=max(2, int(round(m["od"] * s * (1.0 if nose else 0.7)))))
    for n in ("NA", "T0", "B0", "B7"):
        if n in P:
            q = P[n]; c = X(q[0], q[2]); r = 5
            d.ellipse([c[0] - r, c[1] - r, c[0] + r, c[1] + r], fill=(255, 255, 255), outline=INK, width=2)
            lab = {"T0": "T0 / T7", "B0": "B0 / B6"}.get(n, n)
            d.text((c[0] + 7, c[1] - (16 if n != "B7" else -2)), lab, fill=INK, font=LM._font(12))
    d.text((10, 8), title, fill=INK, font=LM._font(15))
    d.text((10, H - 18), "side view, x right, z up; blue: nose rods and the L2's field (solid: 0 deg, dashed: -3 deg)", fill=INK2,
           font=LM._font(11))
    return im


def layouts_chart(rows, pick, today, out, W=1100):
    """one row per family, a dot per layout on the blocked-share axis; filled where it passes every screen gate"""
    fams = [f for f in FAM if any(r["fam"] == f[0] for r in rows)]
    rh, top, left, right = 46, 54, 300, 40
    H = top + rh * len(fams) + 60
    im = Image.new("RGB", (W, H), "white"); d = ImageDraw.Draw(im)
    xmax = 8.0; X = lambda v: left + (W - left - right) * v / xmax
    for k in range(0, 9):
        d.line([X(k), top - 10, X(k), top + rh * len(fams)], fill=GRID, width=1)
        d.text((X(k) - 4, top + rh * len(fams) + 6), f"{k}", fill=INK2, font=LM._font(12))
    d.text((left, top + rh * len(fams) + 24), "share of the L2's field blocked, normal mode, % (E)", fill=INK2, font=LM._font(13))
    d.text((10, 10), "Every guard layout tested on the V2 frame: filled passes every gate, ring fails one", fill=INK, font=LM._font(16))
    for i, (key, lab, col) in enumerate(fams):
        y = top + rh * i + rh // 2
        d.text((10, y - 16), lab, fill=INK, font=LM._font(13))
        fails = sorted({f for r in rows if r["fam"] == key for f in r["fails"]})
        d.text((10, y + 2), ("fails: " + ", ".join(fails))[:52] if fails else "", fill=INK2, font=LM._font(11))
        for r in sorted((r for r in rows if r["fam"] == key), key=lambda r: not r["fails"]):
            cx, cy = X(r["blocked"]), y; rr = 6
            if r["fails"]:
                d.ellipse([cx - rr, cy - rr, cx + rr, cy + rr], fill=(255, 255, 255), outline=col, width=2)
            else:
                d.ellipse([cx - rr - 2, cy - rr - 2, cx + rr + 2, cy + rr + 2], fill=(255, 255, 255))
                d.ellipse([cx - rr, cy - rr, cx + rr, cy + rr], fill=col)
            if r["name"] in (pick, today):
                d.ellipse([cx - 11, cy - 11, cx + 11, cy + 11], outline=INK, width=2)
                d.text((cx - 20, cy - 26), "pick" if r["name"] == pick else "today", fill=INK, font=LM._font(12))
    im.save(out, optimize=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--before", nargs=2, required=True); ap.add_argument("--after", nargs=2, required=True)
    ap.add_argument("--field", required=True); ap.add_argument("--out", default="duet/results")
    ap.add_argument("--labels", nargs=2, default=["Row 29 (today)", "Row 30 (the pick)"])
    a = ap.parse_args()
    res = {}
    for tag, (asm, frm), lab in (("row29", a.before, a.labels[0]), ("row30", a.after, a.labels[1])):
        r = LM.run(asm, frm, 2.0, label=lab, png=os.path.join(a.out, f"overseer_l2_field_{tag}.png"),
                   title=f"{lab}: L2 field from the L2")
        r.pop("png", None); json.dump(r, open(os.path.join(a.out, f"overseer_l2_field_{tag}.json"), "w"), indent=1); res[tag] = r
    ims = [side(asm, frm, f"{lab}: {res[t]['normal']['blocked_pct']:.2f} % blocked (E)")
           for (asm, frm), lab, t in ((a.before, a.labels[0], "row29"), (a.after, a.labels[1], "row30"))]
    im = Image.new("RGB", (sum(i.width for i in ims) + 10, max(i.height for i in ims)), "white")
    im.paste(ims[0], (0, 0)); im.paste(ims[1], (ims[0].width + 10, 0)); im.save(os.path.join(a.out, "overseer_l2_guard_side.png"), optimize=True)
    J = json.load(open(a.field))
    layouts_chart(J["layouts"], J["pick"], J["today"], os.path.join(a.out, "overseer_l2_guard_layouts.png"))
    print({k: v["normal"]["blocked_pct"] for k, v in res.items()})


if __name__ == "__main__":
    main()
