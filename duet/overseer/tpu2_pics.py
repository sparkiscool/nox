"""Pictures of the TPU2 field (PIL and trimesh only; short labels, no numbers): duet/overseer/tpu2_pics/

  field.png         every candidate a dot: safe landing height up, drone grams across; durability or rule fails grey; the pick ringed
  curves.png        force against crush: today's foot and the pick's (and the runners-up), the flat landing's share marked
  section.png       today's foot and the pick's cut through, on the node face, the infill zones coloured
  before_after.png  the Overseer from the side: today's feet and the pick's

    python3 duet/overseer/tpu2_pics.py
"""
import json, math, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "duet", "tests"))
import warnings  # noqa: E402
warnings.filterwarnings("ignore")
import numpy as np  # noqa: E402
from PIL import Image, ImageDraw  # noqa: E402

from duet.overseer import tpu2 as T2  # noqa: E402

PICS = os.path.join(HERE, "tpu2_pics")
FIELD = os.path.join(ROOT, "duet", "results", "overseer_v2_tpu_field.json")
BG, INK, MUTE, GRID = (255, 255, 255), (30, 30, 34), (120, 120, 126), (225, 225, 230)
FAM = {"curve": (64, 140, 200), "two-step": (150, 90, 200), "graded": (90, 170, 160), "shape": (230, 150, 60),
       "height": (220, 70, 80), "footprint": (200, 120, 160), "place": (120, 150, 60), "count": (100, 100, 180),
       "fuse": (160, 110, 70), "tops": (60, 170, 90), "soft mount": (230, 190, 40), "combo": (30, 30, 34)}
ZONE = {"tpu": (64, 140, 200), "soft": (150, 200, 235), "stop": (40, 70, 150), "solid": (25, 50, 110), "node": (232, 168, 70),
        "pctg": (200, 200, 196), "steel": (90, 90, 96), "brass": (196, 160, 60)}


def font(size):
    from duet.bumpers import v2pics as P2
    return P2.font(size)


def txt(dr, xy, s, size=16, fill=INK, anchor="la"):
    dr.text(xy, s, fill=fill, font=font(size), anchor=anchor)


def field_png(J, out):
    rows = J["rows"]
    W, H = 1300, 820
    img = Image.new("RGB", (W, H), BG); dr = ImageDraw.Draw(img)
    L, R, Tp, B = 110, W - 260, 70, H - 90
    xs = [r["mass_g"] for r in rows]; ys = [min(r["h_land"], 200.0) for r in rows]
    x0, x1 = min(xs) - 4, max(xs) + 4; y0, y1 = 0.0, max(ys) * 1.08
    X = lambda v: L + (v - x0) / (x1 - x0) * (R - L)
    Y = lambda v: B - (v - y0) / (y1 - y0) * (B - Tp)
    txt(dr, (24, 18), "Every option tried on V2: safe drop height against the drone's weight", 24)
    dr.line([(L, B), (R, B)], fill=INK, width=2); dr.line([(L, B), (L, Tp)], fill=INK, width=2)
    txt(dr, (R, B + 30), "heavier drone  >", 16, MUTE, "ra")
    txt(dr, (L + 10, Tp - 10), "^ higher safe drop", 16, MUTE, "ls")
    base = next((r for r in rows if r["id"] == "F00"), None)
    if base:
        y = Y(base["h_land"])
        for x in range(L, R, 12):
            dr.line([(x, y), (x + 6, y)], fill=MUTE, width=1)
        txt(dr, (R + 8, y), "today", 15, MUTE, "lm")
        x = X(base["mass_g"])
        for yy in range(Tp, B, 12):
            dr.line([(x, yy), (x, yy + 6)], fill=GRID, width=1)
    pk = (J.get("pick") or {}).get("id"); ru = [r["id"] for r in J.get("runners_up", [])]
    for r in sorted(rows, key=lambda r: r["durability"]["verdict"] == "pass" and r["rules"]["gate"]):
        ok = r["durability"]["verdict"] == "pass" and r["rules"]["gate"]
        c = FAM.get(r["family"], INK) if ok else (190, 190, 195)
        x, y = X(r["mass_g"]), Y(min(r["h_land"], 200.0))
        rad = 8
        if ok:
            dr.ellipse([x - rad, y - rad, x + rad, y + rad], fill=c, outline=INK)
        else:
            dr.ellipse([x - rad, y - rad, x + rad, y + rad], outline=c, width=3)
        if r["id"] == pk:
            dr.ellipse([x - 18, y - 18, x + 18, y + 18], outline=INK, width=3)
            txt(dr, (x + 22, y - 2), "pick", 18, INK, "lm")
        elif r["id"] in ru:
            dr.ellipse([x - 14, y - 14, x + 14, y + 14], outline=MUTE, width=2)
            txt(dr, (x + 18, y), "runner-up", 15, MUTE, "lm")
    ly = Tp + 10
    used = []
    for r in rows:
        if r["family"] not in used:
            used.append(r["family"])
    for f in used:
        c = FAM.get(f, INK)
        dr.ellipse([R + 40, ly - 7, R + 54, ly + 7], fill=c, outline=INK)
        txt(dr, (R + 62, ly), f, 15, INK, "lm"); ly += 26
    dr.ellipse([R + 40, ly - 7, R + 54, ly + 7], outline=(190, 190, 195), width=3)
    txt(dr, (R + 62, ly), "fails a gate", 15, INK, "lm")
    img.save(out, optimize=True)


def curves_png(J, out):
    W, H = 1200, 700
    img = Image.new("RGB", (W, H), BG); dr = ImageDraw.Draw(img)
    L, R, Tp, B = 90, W - 240, 70, H - 80
    sets = [("today", T2.TODAY["B"], (150, 150, 156), 3)]
    if J.get("pick"):
        sp = J["pick"]["spec"].get("feet")
        at = J["pick"]["spec"].get("feet_at") or {}
        if sp:
            sets.append(("pick" if not at else "pick, " + ("corner and end feet" if len(at) == 2 and "B1" in at else "most feet"),
                         sp, (220, 70, 80), 5))
        for k, q in {json.dumps(v, sort_keys=True): (n, v) for n, v in at.items()}.items():
            nodes = sorted(n for n, v in at.items() if json.dumps(v, sort_keys=True) == k)
            sets.append(("pick, " + ("side feet" if set(nodes) == {"B1", "B5"} else "front corners" if set(nodes) == {"B0", "B6"}
                                     else "its other feet"), q[1], (240, 150, 150), 4))
    for r, c in zip(J.get("runners_up", []), ((64, 140, 200), (90, 170, 160))):
        row = next(x for x in J["rows"] if x["id"] == r["id"])
        sp = row["spec"].get("feet")
        if sp:
            sets.append(("runner-up", sp, c, 3))
    curves = []
    for nm, sp, c, w in sets:
        q = {k: v for k, v in sp.items() if not k.startswith("_")}
        Lw = T2.law_full(q)
        curves.append((nm, np.array(Lw), c, w))
    xmax = max(c[1][:, 0].max() for c in curves); fmax = 1500.0
    X = lambda v: L + v / xmax * (R - L)
    Yf = lambda f: B - min(f, fmax) / fmax * (B - Tp)
    txt(dr, (24, 18), "How each foot pushes back as it crushes", 24)
    dr.line([(L, B), (R, B)], fill=INK, width=2); dr.line([(L, B), (L, Tp)], fill=INK, width=2)
    txt(dr, (R, B + 28), "deeper crush  >", 16, MUTE, "ra")
    txt(dr, (L + 10, Tp - 10), "^ push back", 16, MUTE, "ls")
    ys = Yf(1100.0)                       # one foot first: the rim joint B7-B0 lets go near here (F, the field's tilt cases)
    for x in range(L, R, 12):
        dr.line([(x, ys), (x + 6, ys)], fill=MUTE, width=1)
    txt(dr, (R + 10, ys), "one foot down: the frame's", 14, MUTE, "lb")
    txt(dr, (R + 10, ys + 2), "weakest joint lets go", 14, MUTE, "lt")
    ly = Tp + 20
    for nm, a, c, w in curves:
        pts = [(X(x), Yf(f)) for x, f in a]
        dr.line(pts, fill=c, width=w)
        dr.line([(R + 10, ly), (R + 50, ly)], fill=c, width=w); txt(dr, (R + 58, ly), nm, 16, INK, "lm"); ly += 30
    img.save(out, optimize=True)


def section_png(J, out):
    """today's foot and the pick's on the node face, cut through the axis and both screws, the same scale"""
    from duet.bumpers import v2 as V, v2build as VB, v2pics as P2, rdome as RD
    sp = (J.get("pick") or {}).get("spec", {}).get("feet") or T2.TODAY["B"]
    W, H = 1300, 820
    img = Image.new("RGB", (W, H), BG); dr = ImageDraw.Draw(img)
    txt(dr, (24, 18), "Today's foot and the pick, cut through", 24)
    sc = None
    panels = [("today", T2.TODAY["B"]), ("pick", sp)]
    tall = max(float(p["H"]) for _, p in panels)
    for i, (nm, p) in enumerate(panels):
        q = {k: v for k, v in p.items() if not k.startswith("_")}
        with T2._Face(q):
            seat = VB.shift(V.seat_coupon("overseer"), -(RD.PILOT_L + RD.BOSS_WALL))
        b, z = T2.body(q)
        mods = T2.modifiers(q)
        items = [(VB.tm(seat), ZONE["node"])] + [(VB.tm(m), ZONE["brass"]) for m in VB.inserts("overseer")]
        items.append((VB.tm(VB.shift(b, -0.2)), ZONE["tpu"]))
        for name, m, rho in mods[1:]:
            col = ZONE["soft"] if rho < T2.main_rho(q) else ZONE["stop"]
            items.append((VB.tm(VB.shift(b ^ m, -0.2)), col))          # the slicer applies a modifier where the part is
        items.append((VB.tm(VB.shift(z, -0.2)), ZONE["solid"]))
        pl = V.plate().mirror([0, 0, 1]).translate([0, 0, V.OS["boss_h"] + V.OS["plate_t"]])
        items.append((VB.tm(pl), ZONE["pctg"]))
        items += [(VB.tm(m), ZONE["steel"]) for m in VB.screws("overseer")]
        from duet.lib import geom as G
        items.append((VB.tm(G.box([-0.01, -0.01, tall + 0.5], [0.01, 0.01, tall + 0.52])), BG))   # one frame for both panels
        box = (30 + i * 640, 110, 30 + (i + 1) * 640 - 30, H - 120)
        s_ = P2.draw_section(img, box, items, scale=sc, origin=None)
        sc = sc or s_
        txt(dr, ((box[0] + box[2]) // 2, 80), nm, 20, INK, "ma")
    ly = H - 80
    x = 40
    for nm, c in (("soft top", ZONE["soft"]), ("main honeycomb", ZONE["tpu"]), ("stiff stop", ZONE["stop"]), ("solid base", ZONE["solid"]),
                  ("node face", ZONE["node"]), ("plate", ZONE["pctg"]), ("screws", ZONE["steel"])):
        dr.rectangle([x, ly - 9, x + 18, ly + 9], fill=c, outline=INK)
        txt(dr, (x + 26, ly), nm, 15, INK, "lm"); x += 26 + int(dr.textlength(nm, font=font(15))) + 30
    img.save(out, optimize=True)


ASM = os.path.join(HERE, "overseer_duet.assembly.json")
MESHES = os.path.join(HERE, "meshes")
# V2 with the top ring bare (Spark 5 Dec), built by design.main into a folder of its own (TPU2_BARE_ASM, its meshes/ beside it); unset
# or missing, the drawn V2 is used with its top domes left out
ASM_BARE = os.environ.get("TPU2_BARE_ASM", "")


def _hex(c):
    c = c.lstrip("#")
    return tuple(int(c[i:i + 2], 16) for i in (0, 2, 4))


def assembly(asm=ASM, meshes=MESHES):
    """V2's parts as drawn (duet/overseer/overseer_duet.assembly.json, meshes/): [(name, trimesh in world, rgb)]"""
    import trimesh
    A = json.load(open(asm))
    out = []
    for p in A["parts"]:
        f = p.get("file") or p.get("mesh")
        if not f:
            continue
        fp = os.path.join(meshes, os.path.basename(f))
        if not os.path.exists(fp):
            continue
        m = trimesh.load(fp, force="mesh")
        if p.get("pose"):
            m = m.copy(); m.apply_transform(np.array(p["pose"], float))
            if np.linalg.det(np.array(p["pose"], float)[:3, :3]) < 0:
                m.invert()
        out.append((p["name"], m, _hex(p.get("color", "#b4b4b4"))))
    return out


def stretch(m, H_old, H_new, f=3.0):
    """a drawn column (revolved, its crown a flat disk) made H_new tall: the crown and its fillet move out along the axis, the
    floor and the 45 deg base stay (the picture's column; the print file is tpu2_build's)"""
    import trimesh
    fa = m.facets_area
    k = int(np.argmax(fa)); ax = m.facets_normal[k]
    s = m.vertices @ ax
    s0 = s.min()
    mv = s > s0 + H_old - f - 1.0
    v = m.vertices.copy(); v[mv] += ax * (H_new - H_old)
    return trimesh.Trimesh(v, m.faces, process=False)


def before_after_png(J, out):
    """V2 as drawn, from the side and three quarters: today's (top domes on, today's feet, blue) and the pick's (the top ring bare,
    Spark 5 Dec, and the pick's feet, red), the ground under each"""
    pk = J.get("pick") or {}
    sp = pk.get("spec", {})
    parts = assembly()
    if ASM_BARE and os.path.exists(ASM_BARE):
        bare = assembly(ASM_BARE, os.path.join(os.path.dirname(ASM_BARE), "meshes"))
    else:
        bare = [q for q in parts if not q[0].startswith("dome T")]
    W, H = 1600, 900
    img = Image.new("RGB", (W, H), BG); dr = ImageDraw.Draw(img)
    from duet.bumpers import v2pics as P2
    txt(dr, (24, 18), "Overseer V2: today, and with the top ring bare and the pick's feet", 24)
    drop = set(sp.get("drop") or [])
    views = [((0.0001, -1.0, 0.0001), "from the side"), ((0.9, -1.0, 0.45), "three quarters")]
    cells = [(24, 90, W // 2 - 12, H // 2 + 10), (W // 2 + 12, 90, W - 24, H // 2 + 10),
             (24, H // 2 + 60, W // 2 - 12, H - 70), (W // 2 + 12, H // 2 + 60, W - 24, H - 70)]
    for row, (nm, spec, pp) in enumerate((("today", {}, parts), ("pick", sp, bare))):
        items = []
        for name, m, col in pp:
            if name.startswith("dome "):
                n = name.split()[1]; role = n[0]
                if n in drop and nm == "pick":
                    continue
                part = spec.get("feet" if role == "B" else "tops")
                if part:
                    m = stretch(m, T2.TODAY[role]["H"], float(part["H"]))
                    col = (220, 70, 80)
                else:
                    col = (64, 140, 200)
            else:
                col = tuple(int(0.55 * c + 0.45 * 235) for c in col)
            items.append((m, col))
        zmin = min(float(m.vertices[:, 2].min()) for m, _ in items)
        for i, (v, vn) in enumerate(views):
            box = cells[2 * row + i]
            sc = P2.draw_meshes(img, box, items, v, scale=0.62 if i == 0 else 0.55,
                                centre=[0.0, 0.0, -40.0])
            d, r, u = P2.basis(v)
            c = np.array([0.0, 0.0, -40.0])
            if i == 0:
                y = (box[1] + box[3]) / 2 - (np.array([0, 0, zmin]) - c) @ u * sc
                dr.line([(box[0] + 20, y), (box[2] - 20, y)], fill=INK, width=2)
            txt(dr, (box[0] + 6, box[1] - 4), f"{nm}, {vn}", 18, INK)
    txt(dr, (24, H - 40), "blue: today's TPU feet and tops; red: the pick's feet; the black line is the ground", 16, MUTE)
    img.save(out, optimize=True)


def coupons_png(out):
    """the drop coupons' print pictures (tpu2_build.py: duet/bumpers/print_v3/pics) beside today's foot, the control"""
    from PIL import ImageChops
    R = json.load(open(os.path.join(ROOT, "duet", "bumpers", "print_v3", "results.json")))
    ims = [("today's foot (the control)", os.path.join(ROOT, "duet", "bumpers", "print_v2", "pics", "overseer_foot_tpu.png"))]
    for c in R["coupons"]:
        f = os.path.join(ROOT, "duet", "bumpers", "print_v3", "pics", os.path.basename(c["files"][0]["file"])[:-4] + ".png")
        ims.append((f"the {c['kind']}'s {c['role']}", f))
    w, gap = 760, 16
    tiles = []
    for lab, f in ims:
        if not os.path.exists(f):
            continue
        im = Image.open(f).convert("RGB")
        im = im.crop((0, 100, im.width, im.height - 40))
        bb = ImageChops.difference(im, Image.new("RGB", im.size, BG)).getbbox()
        if bb:
            im = im.crop((max(0, bb[0] - 8), max(0, bb[1] - 8), min(im.width, bb[2] + 8), min(im.height, bb[3] + 8)))
        im = im.resize((w, round(im.height * w / im.width)), Image.LANCZOS)
        t = Image.new("RGB", (w, im.height + 34), BG)
        txt(ImageDraw.Draw(t), (6, 6), lab, 20)
        t.paste(im, (0, 34))
        tiles.append(t)
    if not tiles:
        return
    cols = 2
    rows = [tiles[i:i + cols] for i in range(0, len(tiles), cols)]
    Ht = sum(max(t.height for t in r) for r in rows) + gap * (len(rows) + 1) + 50
    S = Image.new("RGB", (cols * w + gap * (cols + 1), Ht), BG)
    txt(ImageDraw.Draw(S), (gap, 12), "The drop coupons to print, beside today's foot", 24)
    y = 50 + gap
    for r in rows:
        for j, t in enumerate(r):
            S.paste(t, (gap + j * (w + gap), y))
        y += max(t.height for t in r) + gap
    S.save(out, optimize=True)


def main():
    os.makedirs(PICS, exist_ok=True)
    J = json.load(open(FIELD))
    field_png(J, os.path.join(PICS, "field.png"))
    curves_png(J, os.path.join(PICS, "curves.png"))
    section_png(J, os.path.join(PICS, "section.png"))
    before_after_png(J, os.path.join(PICS, "before_after.png"))
    if os.path.exists(os.path.join(ROOT, "duet", "bumpers", "print_v3", "results.json")):
        coupons_png(os.path.join(PICS, "coupons.png"))
    print("pictures in", PICS)


if __name__ == "__main__":
    main()
