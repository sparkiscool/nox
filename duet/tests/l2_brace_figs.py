"""The B7 brace study's pictures (4 Dec): the field of braces tried on row 30's nose (one top-view panel a family, every layout on a
landing / L2 mode chart) and the nose before and after (row 29 today, row 30 unbraced, the pick). PIL only. Reads only
duet/results/overseer_l2_brace.json (scratch merge of the brace screens and builds) and duet/results/overseer_l2_guard.json.

    python3 duet/tests/l2_brace_figs.py [--out duet/results]
writes overseer_l2_brace_layouts.png, overseer_l2_brace_before_after.png
"""
import argparse, json, os, sys
from PIL import Image, ImageDraw
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import l2_members as LM   # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
INK, INK2, GREY, PASS, FAIL, ADD, PICK = (25, 25, 25), (102, 102, 102), (200, 200, 200), (0, 138, 23), (190, 60, 50), (244, 114, 48), (37, 125, 224)
O = (270.49, 0.0, -30.35)                 # the L2's optical centre (C)
F = LM._font


class _Clip:
    """draws into its own image the size of a box, pasted onto the page by done(): nothing spills out of the box"""
    def __init__(self, im, box):
        self.im, self.box = im, [int(v) for v in box]
        self.sub = Image.new("RGB", (self.box[2] - self.box[0], self.box[3] - self.box[1]), "white"); self.d = ImageDraw.Draw(self.sub)

    def done(self):
        self.im.paste(self.sub, (self.box[0], self.box[1]))


def view(d, fr, box, rng, axes, hi=(), hi_col=ADD, base_col=GREY, page=None):
    """members of a frame in one view: axes (0, 1) top (x up, y left), (0, 2) side (x right, z up); hi: members to draw thick.
    page: the page image, to clip the view to its box (then X maps to the page and the drawing is pasted at the end)"""
    clip = _Clip(page, box) if page is not None else None
    if clip:
        d = clip.d; ox, oy = clip.box[0], clip.box[1]; box = (0, 0, clip.box[2] - ox, clip.box[3] - oy)
    x0, y0, x1, y1 = box; (a0, a1), (b0, b1) = rng; s = min((x1 - x0) / (b1 - b0), (y1 - y0) / (a1 - a0))
    P = fr["nodes"]

    def X(p):
        if axes == (0, 1):
            return (x0 + (b1 - p[1]) * s, y0 + (a1 - p[0]) * s)      # x up, y to the left
        return (x0 + (p[0] - a0) * s, y0 + (b1 - p[2]) * s)         # side: x right, z up
    hs = {tuple(sorted(h)) for h in hi}
    for a, b, dmm in fr["members"]:
        if a in P and b in P and tuple(sorted((a, b))) not in hs:
            d.line([X(P[a]), X(P[b])], fill=base_col, width=2 if dmm > 4 else 1)
    for a, b in hi:
        if a in P and b in P:
            d.line([X(P[a]), X(P[b])], fill=hi_col, width=4)
    c = X(O); d.ellipse([c[0] - 6, c[1] - 6, c[0] + 6, c[1] + 6], outline=PICK, width=2)
    for n in ("B7", "NA"):
        if n in P:
            q = X(P[n]); d.ellipse([q[0] - 3, q[1] - 3, q[0] + 3, q[1] + 3], fill=INK)
            d.text((q[0] + 5, q[1] - 7), n, fill=INK, font=F(11))
    if clip:
        clip.done()
        return lambda p: (X(p)[0] + ox, X(p)[1] + oy)
    return X


def short(r):
    """a layout's name for a panel line: the round's base first (R4 / R5 run on a built frame), sections shortened"""
    s = r["layout"].replace(" (row 29 nose check)", "").replace(" (CF doubled)", "").replace(" rod3L", "")
    s = s.replace("CB0 + T67 + ", "CB0+T67+").replace("T67 + ", "T67+")
    pre = {"4": "R4 ", "5": "R5 "}.get(r["round"], "")
    if r["base"].startswith("built CML"):
        pre += "CML6+LIM+"
    elif r["base"].startswith("built CS 3 + CTF"):
        pre += "CS3+CTF3+LIM+T67 "
    elif r["base"].startswith("built CS"):
        pre += "CS3+LIM+"
    return pre + s


def layouts(J, out, W=1200):
    rows = J["screen"]; fams = {}
    for r in rows:
        fams.setdefault(r["family"], []).append(r)
    braced = [(k, sorted(v, key=lambda r: -r["worst_cm"])) for k, v in fams.items() if any(r["added"] for r in v)]
    braced.sort(key=lambda kv: -max(r["worst_cm"] for r in kv[1]))
    pw, ph, cols = 290, 330, 4; nrow = (len(braced) + cols - 1) // cols
    ch = 380; H = 60 + nrow * ph + ch + 40
    im = Image.new("RGB", (W, H), "white"); d = ImageDraw.Draw(im)
    d.text((10, 10), "Bracing B7 without NA-B7: every family tried on row 30's nose (top view, nose up; orange = the new members)",
           fill=INK, font=F(16))
    d.text((10, 32), "Lines: worst landing cm (F), L2 mount Hz (F), layout; green passes every gate. R4 / R5: run on a built frame "
           "(CS3 = B7-CS+- 3 mm, LIM = the limiters' deeper sockets, T67 = T0-T1 / T6-T7 deeper)", fill=INK2, font=F(12))
    for k, (fam, v) in enumerate(braced):
        cx, cy = 10 + (k % cols) * (pw + 6), 56 + (k // cols) * ph
        ok = any(r["pass"] for r in v)
        d.rectangle([cx, cy, cx + pw, cy + ph - 8], outline=PASS if ok else GREY, width=2 if ok else 1)
        best = next((r for r in v if r["added"]), v[0])
        hi = [tuple(a["name"].split("-", 1)) for a in best["added"]]
        hi = [(h[0], h[1]) if h[1] in J["frame"]["nodes"] else (best["added"][i]["name"][:2], best["added"][i]["name"][3:]) for i, h in enumerate(hi)]
        view(d, J["frame"], (cx + 8, cy + 26, cx + pw - 8, cy + 190), ((-300, 400), (-300, 300)), (0, 1), hi=hi)
        d.text((cx + 6, cy + 4), fam[:44], fill=INK, font=F(12))
        y = cy + 196
        for r in v[:7]:
            col = PASS if r["pass"] else (INK2 if r["worst_cm"] >= 40.5 else FAIL)
            lab = short(r)
            d.text((cx + 6, y), f"{r['worst_cm']:5.1f} {r['l2_hz'] or 0:6.1f}", fill=col, font=F(10))
            d.text((cx + 76, y), lab[:36], fill=col, font=F(10))
            y += 16
    # every layout: worst landing against the L2 mount's mode
    top = 60 + nrow * ph; left, right, bot = 70, W - 30, top + ch - 50
    xs = lambda v: left + (min(max(v, 0.0), 50.0) / 50.0) * (right - left)
    ys = lambda v: bot - (min(max(v, 97.0), 107.0) - 97.0) / 10.0 * (bot - top - 30)
    d.text((10, top), "Every layout: worst landing (F, today's landing.py) against the L2 mount's mode (F); gates dashed", fill=INK, font=F(14))
    for v in range(0, 51, 10):
        d.line([xs(v), top + 30, xs(v), bot], fill=(235, 235, 235)); d.text((xs(v) - 6, bot + 4), str(v), fill=INK2, font=F(11))
    for v in range(97, 108, 2):
        d.line([left, ys(v), right, ys(v)], fill=(235, 235, 235)); d.text((left - 30, ys(v) - 6), str(v), fill=INK2, font=F(11))
    for k in range(int(top + 30), int(bot), 8):
        d.line([xs(40.5), k, xs(40.5), k + 4], fill=PICK)
    for k in range(left, right, 8):
        d.line([k, ys(100.0), k + 4, ys(100.0)], fill=PICK)
    d.text((xs(40.5) + 4, top + 32), "40.5 cm (today)", fill=PICK, font=F(11)); d.text((left + 4, ys(100.0) - 14), "100 Hz", fill=PICK, font=F(11))
    d.text((left + (right - left) / 2 - 60, bot + 20), "worst landing, cm (F)", fill=INK2, font=F(12))
    for r in rows:
        if r["l2_hz"] is None:
            continue
        p = (xs(r["worst_cm"]), ys(r["l2_hz"])); c = PASS if r["pass"] else GREY
        d.ellipse([p[0] - 4, p[1] - 4, p[0] + 4, p[1] + 4], fill=c if r["pass"] else None, outline=c, width=2)
    for i, (n, b) in enumerate(J["built"].items()):
        p = (xs(b["worst"]), ys(b["l2_hz"])); c = PICK if n == J["pick"] else INK
        d.rectangle([p[0] - 5, p[1] - 5, p[0] + 5, p[1] + 5], outline=c, width=2)
        d.text((p[0] - 4, p[1] + 6 if i % 2 else p[1] - 20), str(i + 1), fill=c, font=F(12))
    # the built ones (the free cells of the last panel row): the pick's new members and every build's numbers
    k = len(braced)
    if k % cols:
        cx, cy = 10 + (k % cols) * (pw + 6), 56 + (k // cols) * ph; wbox = W - 10 - cx
        d.rectangle([cx, cy, cx + wbox, cy + ph - 8], outline=PICK, width=2)
        d.text((cx + 6, cy + 4), "Built whole (squares on the chart below): the pick (row 31) is 5", fill=INK, font=F(12))
        base = {tuple(sorted(m[:2])) for m in J["frames"]["row30"]["members"]}
        new = [tuple(m[:2]) for m in J["frames"]["pick"]["members"] if tuple(sorted(m[:2])) not in base]
        view(d, J["frames"]["pick"], (cx + 8, cy + 26, cx + 260, cy + 200), ((-300, 400), (-300, 300)), (0, 1), hi=new)
        y = cy + 30; tx = cx + 270
        d.text((tx, y), "   blocked %   g (M)   worst / flat / tilt / XB7 cm   L2 Hz", fill=INK2, font=F(11)); y += 18
        for i, (n, b) in enumerate(J["built"].items()):
            ok = b["worst"] >= 40.5 and b["l2_hz"] >= 100.0
            c = PICK if n == J["pick"] else (PASS if ok else FAIL)
            d.text((tx, y), f"{i + 1}  {n}", fill=c, font=F(11)); y += 15
            d.text((tx + 14, y), f"{b['blocked']:.2f}   {b['mass_asm']:.1f}   {b['worst']:.1f} / {b['flat']:.1f} / {b['tilt']:.1f} / "
                                 f"{b['xb7']:.1f}   {b['l2_hz']:.1f}   {'PASS' if ok else 'fails'}", fill=c, font=F(11)); y += 19
    im.save(out)


def before_after(J, G, out, W=1200):
    cols = [("Row 29, today: NA-B7 in", J["frames"]["row29"], G["built"]["row29"], None),
            ("Row 30: NA-B7 out, unbraced", J["frames"]["row30"], G["built"][G["flag_key"]], None),
            ("Row 31, the pick: B7 braced behind the field", J["frames"]["pick"], None, J["built"][J["pick"]])]
    pw = (W - 40) // 3; H = 760
    im = Image.new("RGB", (W, H), "white"); d = ImageDraw.Draw(im)
    d.text((10, 10), "The nose before and after: side (x right, z up) and top (nose up); blue ring = the L2's optical centre",
           fill=INK, font=F(16))
    base = {tuple(sorted(m[:2])) for m in J["frames"]["row29"]["members"]}
    for k, (t, fr, g, b) in enumerate(cols):
        cx = 10 + k * (pw + 10)
        new = [tuple(m[:2]) for m in fr["members"] if tuple(sorted(m[:2])) not in base]
        d.text((cx, 40), t[:52], fill=INK, font=F(14))
        X = view(d, fr, (cx, 64, cx + pw, 300), ((-40, 420), (-170, 80)), (0, 2), hi=new, page=im)
        e = (0.259, 0.966)                           # the L2's base plane in the side view (normal (0.966, 0, -0.259)): its field is ahead
        for j in range(-14, 12, 2):
            p0, p1 = (O[0] + e[0] * 10 * j, 0, O[2] + e[1] * 10 * j), (O[0] + e[0] * 10 * (j + 1), 0, O[2] + e[1] * 10 * (j + 1))
            d.line([X(p0), X(p1)], fill=PICK, width=1)
        d.text((X((O[0] - 40, 0, -150))[0], X((0, 0, -150))[1]), "L2 base plane: its field is ahead", fill=PICK, font=F(10))
        view(d, fr, (cx + 20, 310, cx + pw - 20, 560), ((-120, 420), (-300, 300)), (0, 1), hi=new, page=im)
        if b is None:
            L = [f"blocked {g['blocked_pct']:.2f} % (E)", f"landing worst {g['landing_worst_cm']:.1f} cm (F)",
                 f"flat {g['landing_flat_cm']:.1f} / tilt {g['landing_tilt_cm']:.1f} / XB7 {g['landing_corner_cm']:.1f}",
                 f"L2 mount {g['l2_hz']:.1f} Hz (F)", f"mass {g['mass_g']:.1f} g (M)"]
            if k == 0 and J.get("today_v2"):
                L.append(f"landing model v2: worst {J['today_v2']['summary']['worst_cm']:.1f} cm (F)")
        else:
            L = [f"blocked {b['blocked']:.2f} % (E)", f"landing worst {b['worst']:.1f} cm (F)",
                 f"flat {b['flat']:.1f} / tilt {b['tilt']:.1f} / XB7 {b['xb7']:.1f}", f"L2 mount {b['l2_hz']:.1f} Hz (F)",
                 f"mass {b['mass_asm']:.1f} g (M)"]
            L += ["deeper sockets: RC-T0 / T7, T0-T1 / T6-T7,", "CMB-RB, B1 / B5-CS (one size up)"]
            if b.get("v2"):
                L.append(f"landing model v2: worst {b['v2']['summary']['worst_cm']:.1f} cm (F)")
        for i, s in enumerate(L):
            d.text((cx + 4, 572 + 20 * i), s, fill=INK, font=F(13))
        if new:
            d.text((cx + 4, 572 + 20 * len(L) + 6), "orange: members not in row 29", fill=ADD, font=F(11))
    im.save(out)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--out", default=os.path.join(ROOT, "duet/results")); a = ap.parse_args()
    J = json.load(open(os.path.join(ROOT, "duet/results/overseer_l2_brace.json")))
    G = json.load(open(os.path.join(ROOT, "duet/results/overseer_l2_guard.json")))
    layouts(J, os.path.join(a.out, "overseer_l2_brace_layouts.png"))
    before_after(J, G, os.path.join(a.out, "overseer_l2_brace_before_after.png"))
    print("wrote", a.out)


if __name__ == "__main__":
    main()
