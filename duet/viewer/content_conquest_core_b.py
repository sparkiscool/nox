"""add the card "The Conquest core (5 Dec)" at the top of content.json "overnight": pictures only, short labels in them.
  1. the core: four open props spaced out, the pack upright in the middle, the FS3 lidar at the front, the electronics at the back,
     the side frames for the bumpers (render of duet/conquest/core_b/conquest_core_b.assembly.json)
  2. from above: the props' discs and the frame, only the arms and their braces under the discs (the wash)
  3. from the side: the lidar ahead of the front tips, the pack tower, the braced arms, the electronics behind the rear tips
Numbers live in duet/conquest/core_b/NOTES.md, not on the page (Spark: no data on the page).

    python3 duet/viewer/content_conquest_core_b.py [repo root] [--image-only]
"""
import base64, json, math, os, sys
import numpy as np
import trimesh
from PIL import Image, ImageDraw, ImageFont

ARGS = [a for a in sys.argv[1:] if not a.startswith("--")]
ROOT = ARGS[0] if ARGS else os.environ.get("NOX_ROOT", os.path.abspath(os.path.join(os.path.dirname(__file__), "../..")))
sys.path.insert(0, ROOT)
from duet.viewer.node_poster import render                      # noqa: E402
from duet.viewer.content_node_preview import decimate           # noqa: E402
from duet.conquest.core_b import geom as G                      # noqa: E402

P = os.path.join(ROOT, "duet/viewer/content.json")
ASM = os.path.join(ROOT, "duet/conquest/core_b/conquest_core_b.assembly.json")
HP = os.path.join(ROOT, "duet/conquest/core_b/hardpoints.json")
OUT = os.path.join(ROOT, "duet/conquest/core_b/conquest_core_card.jpg")
TITLE = "The Conquest core (5 Dec)"
BG, INK, DIM = (10, 37, 64), (235, 241, 247), (160, 182, 204)
COL = dict(core=(159, 180, 201), pods=(120, 150, 180), carbon=(70, 70, 82), props=(98, 150, 230), pack=(236, 172, 72),
           electronics=(98, 210, 162), sensors=(230, 110, 90))
STUD = (255, 92, 138)


def font(sz, bold=False):
    f = "/usr/share/fonts/truetype/dejavu/DejaVuSans" + ("-Bold" if bold else "") + ".ttf"
    return ImageFont.truetype(f, sz) if os.path.exists(f) else ImageFont.load_default()


def posed_mesh(p, target):
    m = trimesh.load(os.path.join(ROOT, p["mesh"]), force="mesh")
    if p.get("pose"):
        m.apply_transform(np.array(p["pose"]))
    V, F = decimate(np.asarray(m.vertices, float), np.asarray(m.faces, int), target)
    return V, F


def legend(d, x, y, items, f):
    for t, c in items:
        d.text((x, y), t, fill=c, font=f); x += d.textlength(t, font=f) + 26


def core_panel(A, W=1150, H=640):
    objs = []
    for p in A["parts"]:
        if not p.get("mesh") or p["group"] not in COL:
            continue
        n = p["name"]
        if "keep-out" in n or n.startswith("wires"):
            continue
        tgt = 2500 if n.startswith(("prop", "carbon")) else 900
        V, F = posed_mesh(p, tgt)
        objs.append((V, F, COL[p["group"]]))
    r = render(objs, cam=(0.55, -0.85, 0.6), W=W, H=H - 70)
    im = Image.new("RGB", (W, H), BG); im.paste(r, (0, 70))
    d = ImageDraw.Draw(im)
    d.text((16, 10), "The core", fill=INK, font=font(28, True))
    legend(d, 175, 16, (("open props", COL["props"]), ("pack upright in the middle", COL["pack"]), ("lidar front", COL["sensors"]),
                        ("electronics back", COL["electronics"]), ("printed", COL["core"]), ("carbon", (200, 200, 210))), font(19))
    return im


def plan_panel(A, W=1150, H=760):
    """from above: the discs, the members (thick under the discs only where they are arms or braces), the side frames, the studs"""
    im = Image.new("RGB", (W, H), BG); d = ImageDraw.Draw(im)
    d.text((16, 10), "From above", fill=INK, font=font(28, True))
    ext = G.A + G.R + 140.0
    s = (H - 110) / (2 * ext); cx, cy = W / 2, 60 + (H - 110) / 2
    X = lambda x, y: (cx - y * s, cy - x * s)          # nose up, left to the left
    for mx, my in G.MOTORS:
        x, y = X(mx, my); r = G.R * s; rw = G.WASH_R * s
        d.ellipse((x - rw, y - rw, x + rw, y + rw), outline=(40, 80, 120), width=1)
        d.ellipse((x - r, y - r, x + r, y + r), outline=COL["props"], width=2, fill=(20, 60, 100))
    for c in A["carbon"]:
        a, b = c["ends"]
        w = 4 if c["section"].startswith("6x4") else 2
        d.line([X(*a[:2]), X(*b[:2])], fill=(200, 200, 210), width=w)
    for p in A["parts"]:
        if p.get("cg") is None or p["group"] not in ("pack", "sensors", "electronics", "pods") or p["mass_g"] < 5:
            continue
        x, y = X(*p["cg"][:2]); rr = 7 if p["group"] != "pack" else 14
        d.ellipse((x - rr, y - rr, x + rr, y + rr), fill=COL[p["group"]])
    try:
        for h in json.load(open(HP))["points"]:
            x, y = X(*h["at"][:2]); d.ellipse((x - 5, y - 5, x + 5, y + 5), fill=STUD)
    except Exception:
        pass
    f = font(19)
    xa, ya = X(G.A, G.A); xb, yb = X(-G.A, G.A)          # the front left and rear left discs: the gap between their tips
    d.line([(xa, ya + G.R * s), (xa, yb - G.R * s)], fill=INK, width=3)
    for yy in (ya + G.R * s, yb - G.R * s):
        d.line([(xa - 8, yy), (xa + 8, yy)], fill=INK, width=3)
    ym = (ya + yb) / 2; xl = 30
    d.text((xl, ym - 34), "tip to tip gap", fill=INK, font=f)
    d.line([(xl + d.textlength("tip to tip gap", font=f) + 6, ym - 22), (xa - 4, ym)], fill=DIM, width=1)
    legend(d, 16, H - 40, (("props", COL["props"]), ("wash edge", (90, 130, 170)), ("carbon", (200, 200, 210)),
                           ("bumper studs", STUD), ("nose up", DIM)), f)
    return im


def side_panel(A, W=1150, H=460):
    """from the side (looking at the left): prop band, the members, the boxes of the pack, lidar and electronics"""
    im = Image.new("RGB", (W, H), BG); d = ImageDraw.Draw(im)
    d.text((16, 10), "From the side", fill=INK, font=font(28, True))
    xs = []
    for p in A["parts"]:
        if p.get("mesh") and p["group"] in ("sensors", "electronics", "pods"):
            xs.append(p["cg"][0])
    ext = max(abs(min(xs)), abs(max(xs)), G.A + G.R) + 80
    s = (W - 60) / (2 * ext); cx, cz = W / 2, 200
    X = lambda x, z: (cx + x * s, cz - z * s)
    for mx in (G.A, -G.A):
        a, b = X(mx - G.R, 7), X(mx + G.R, 0)
        d.rectangle((a[0], a[1], b[0], b[1]), fill=COL["props"])
        for k in range(5):
            xx = mx - G.R + (k + 0.5) * 2 * G.R / 5
            d.line([X(xx, -6), X(xx, -150)], fill=(40, 80, 120), width=1)
    for c in A["carbon"]:
        a, b = c["ends"]
        if a[1] < -1 and b[1] < -1:
            continue                                  # the right side's mirror
        w = 4 if c["section"].startswith("6x4") else 2
        d.line([X(a[0], a[2]), X(b[0], b[2])], fill=(200, 200, 210), width=w)
    for p in A["parts"]:
        if not p.get("mesh") or p["group"] not in ("pack", "sensors", "electronics", "pods", "core"):
            continue
        if p["name"].startswith(("side node right", "camera right")) or "keep-out" in p["name"]:
            continue
        m = trimesh.load(os.path.join(ROOT, p["mesh"]), force="mesh")
        if p.get("pose"):
            m.apply_transform(np.array(p["pose"]))
        lo, hi = m.bounds
        a, b = X(lo[0], hi[2]), X(hi[0], lo[2])
        d.rectangle((a[0], a[1], b[0], b[1]), outline=COL[p["group"]], width=2)
    f = font(19)
    lid = [p for p in A["parts"] if p["name"].startswith("Tianmu")][0]
    x, z = X(lid["cg"][0], lid["cg"][2] + 45)
    d.text((x - 60, z - 30), "lidar ahead of the tips", fill=COL["sensors"], font=f)
    x, z = X(-G.A, -150)
    d.text((x - 40, z + 6), "wash", fill=(90, 130, 170), font=f)
    legend(d, 16, H - 40, (("props", COL["props"]), ("pack", COL["pack"]), ("lidar", COL["sensors"]), ("electronics", COL["electronics"]),
                           ("printed", COL["core"]), ("carbon", (200, 200, 210)), ("nose right", DIM)), f)
    return im


def sheet():
    A = json.load(open(ASM))
    panels = [core_panel(A), plan_panel(A), side_panel(A)]
    W = max(p.width for p in panels); H = sum(p.height for p in panels) + 14 * (len(panels) + 1)
    S = Image.new("RGB", (W + 28, H), (6, 24, 43)); y = 14
    for p in panels:
        S.paste(p, (14, y)); y += p.height + 14
    S.save(OUT, "JPEG", quality=80, optimize=True, progressive=True)
    return OUT


def main():
    sheet()
    if "--image-only" in sys.argv:
        print("image:", OUT, os.path.getsize(OUT) // 1024, "kB")
        return
    u = "data:image/jpeg;base64," + base64.b64encode(open(OUT, "rb").read()).decode()
    pic = (f'<figure style="margin:4px 0"><img src="{u}" alt="the Conquest core: four open props spaced out, the pack upright '
           f'in the middle, lidar front, electronics back, side frames for the bumpers; from above; from the side" '
           f'style="width:100%;max-width:1150px;height:auto;display:block;margin:0 auto;border-radius:6px"></figure>')
    C = json.load(open(P))
    ov = C.setdefault("overnight", dict(lede="", groups=[]))
    ov["groups"] = [g for g in ov.get("groups", []) if g.get("title") != TITLE]
    ov["groups"].insert(0, dict(title=TITLE, wide=True, svg=pic))
    C["overnight"] = ov
    json.dump(C, open(P, "w"), indent=1)
    print("Conquest core card written:", os.path.getsize(OUT) // 1024, "kB")


if __name__ == "__main__":
    main()
