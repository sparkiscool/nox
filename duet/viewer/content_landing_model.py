"""add the landing model check (REDO item 1, Spark 4 Dec: "research and testing for each design choice") to the page: one card at
the top of content.json "overnight", titled "How landings are scored, checked (4 Dec)".

Reads only committed results: duet/results/landing_model_field_table.json (duet/tests/landing_field_report.py, from the
field run duet/tests/landing_field.py) and the coupon pictures in duet/coupons/landing_model/pics/ (build.py there). Builds one
sheet of the coupon pictures (pics/sheet.png). The repo root is this file's own (or NOX_ROOT), so a worktree writes its own
content.json:
    python3 duet/viewer/content_landing_model.py
"""
import base64, json, os
from PIL import Image, ImageChops, ImageDraw, ImageFont

ROOT = os.environ.get("NOX_ROOT") or os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
P = os.path.join(ROOT, "duet/viewer/content.json")
D = "duet/coupons/landing_model"
TITLE = "How landings are scored, checked (4 Dec)"
SHEET = [("pull_rod3_d9_w2", "Pull, 3 mm rod, 9 deep (x3)"), ("pull_rod3_d13_w3", "Pull, 3 mm rod, 13.5 deep (x3)"),
         ("pull_rod3_anchor", "Pull anchor, 3 mm (x6)"), ("pull_tube64_d12_w2", "Pull, 6 x 4 tube, 12 deep (x3)"),
         ("pull_tube64_anchor", "Pull anchor, tube (x3)"), ("bend_rod3_z", "Side bend, 3 mm, upright (x3)"),
         ("bend_rod3_xy", "Side bend, 3 mm, lying (x3)"), ("bend_tube64_z", "Side bend, 6 x 4 tube (x3)"),
         ("node_drop_scout", "Node drop, Scout (x3)"), ("node_drop_cradle_scout", "Cradle, Scout (x1)"),
         ("node_drop_overseer", "Node drop, Overseer (x3)"), ("node_drop_cradle_overseer", "Cradle, Overseer (x1)")]


def crop(path, pad=10):
    im = Image.open(path).convert("RGB")
    bg = Image.new("RGB", im.size, (255, 255, 255))
    bb = ImageChops.difference(im, bg).getbbox()
    if not bb:
        return im
    x0, y0, x1, y1 = bb
    return im.crop((max(0, x0 - pad), max(0, y0 - pad), min(im.width, x1 + pad), min(im.height, y1 + pad)))


def font(sz):
    for f in ("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", "/usr/share/fonts/dejavu/DejaVuSans.ttf"):
        if os.path.exists(f):
            return ImageFont.truetype(f, sz)
    return ImageFont.load_default()


def sheet(w=420, cols=3, gap=14, cap=26):
    tiles = []
    for name, label in SHEET:
        fp = os.path.join(ROOT, D, "pics", name + ".png")
        if not os.path.exists(fp):
            continue
        im = crop(fp)
        im = im.resize((w, round(im.height * w / im.width)), Image.LANCZOS)
        tiles.append((im, label))
    if not tiles:
        return None
    F = font(17)
    rows = [tiles[i:i + cols] for i in range(0, len(tiles), cols)]
    H = sum(max(im.height for im, _ in r) + cap for r in rows) + gap * (len(rows) + 1)
    S = Image.new("RGB", (cols * w + gap * (cols + 1), H), (255, 255, 255))
    dr = ImageDraw.Draw(S)
    y = gap
    for r in rows:
        for j, (im, label) in enumerate(r):
            x = gap + j * (w + gap)
            dr.text((x + 4, y), label, fill=(40, 40, 40), font=F)
            S.paste(im, (x, y + cap))
        y += max(im.height for im, _ in r) + cap + gap
    out = os.path.join(ROOT, D, "pics", "sheet.png")
    S = S.convert("P", palette=Image.ADAPTIVE, colors=128)
    S.save(out, optimize=True)
    return os.path.relpath(out, ROOT)


def img(path, alt, w):
    fp = os.path.join(ROOT, path)
    if not path or not os.path.exists(fp):
        return ""
    u = "data:image/png;base64," + base64.b64encode(open(fp, "rb").read()).decode()
    return (f'<figure style="margin:4px 0"><img src="{u}" alt="{alt}" style="width:100%;max-width:{w}px;height:auto;display:block;'
            f'margin:0 auto;background:#fff;border-radius:6px"></figure>')


def get(T, key):
    return next((r for r in T["rows"] if r["key"] == key), None)


def c(r, d, detail=True):
    if not r or not r.get(d):
        return "n/a"
    x = r[d]
    s = f"{x['h']:.0f}" if x["h"] >= 10 else f"{x['h']:.1f}"
    if not detail:
        return s
    bits = [b for b in (x["case"], x["check"]) if b]
    return f"{s}: {', '.join(bits)}" if bits else s


# (label on the page, the field row key)
ROWS = [
    ("Today: one quasi-static event, glue 10 MPa, rods never fail", "qs:today"),
    ("Glue 4 MPa (research rule 26)", "qs:glue 4"),
    ("Glue 6 MPa", "qs:glue 6"),
    ("Socket bearing 20 MPa", "qs:bearing 20"),
    ("No layer rule", "qs:layers off"),
    ("Rods able to fail", "qs:rods buckled"),
    ("Tilts at 45 deg", "tilt:tilt 45 (faces and feet):today"),
    ("Bumper rate 1.0 (today 1.5)", "rate:bumper rate 1.0:today"),
    ("Only the effective mass on one-foot hits", "meff:today"),
    ("Dynamic with damping, today's values", "dyn:today"),
    ("Pick, screen: quasi-static, glue 6, rate 1.2", "qs:v2"),
    ("Pick: dynamic, glue 6, rate 1.2, every case confirmed", "dyn:v2 confirmed"),
    ("Pick with rods able to fail (six ladder cases)", "dyn:v2 rods"),
    ("Pick, floor sliding freely (on each drone's six-case worst)", "dynvar:friction free"),
]


def main():
    T = json.load(open(os.path.join(ROOT, "duet/results/landing_model_field_table.json")))
    C = json.load(open(P))
    rows = [[lab, c(get(T, k), "scout"), c(get(T, k), "overseer")] for lab, k in ROWS if get(T, k)]
    t, p, q = get(T, "qs:today"), get(T, "dyn:v2 confirmed"), get(T, "qs:v2")
    pr = get(T, "dyn:v2 rods")
    B = T.get("bump", {})

    def flip(d):
        b = B.get(d)
        if not b:
            return f"{d.capitalize()}: not run yet."
        out, hs = {}, {}
        for label, cb, ca in b["rows"]:
            if cb and ca:
                out[label] = "B" if cb["h"] > ca["h"] + 0.05 else "B_alt" if ca["h"] > cb["h"] + 0.05 else "tie"
                hs[label] = (cb["h"], ca["h"])
        qs_t = out.get("QS, Today", "n/a")
        pk = next((k for k in out if k.startswith("The pick, confirmed")), None) or next((k for k in out if k.startswith("The pick")), None)
        dy = f"{out[pk]} ({hs[pk][0]:.0f} against {hs[pk][1]:.0f} cm)" if pk else "(not run)"
        n = {v: sum(1 for x in out.values() if x == v) for v in ("B", "B_alt", "tie")}
        return (f"Bumpers, {d.capitalize()} (B {b['forms'].get('B')}, B_alt {b['forms'].get('B_alt')}, on the bumper study's "
                f"model): today's model picks {qs_t}, the pick picks {dy}; over the {len(out)} models tried B wins {n['B']}, "
                f"B_alt {n['B_alt']} (F).")

    nvar = sum(1 for r in T["rows"] if r.get("scout") or r.get("overseer"))
    text = (f"Every comparison on both drones is scored by the height each one survives a landing. That model was never "
            f"checked, so it was run in {nvar} forms (F) on both V2 frames: failure values across their published "
            f"ranges, tilts from 10 to 45 deg, the bumper rate from 1.0 to 2.0, effective mass, and a full dynamic solve with "
            f"damping. Today's model gives the Scout {c(t, 'scout', False)} cm and the Overseer {c(t, 'overseer', False)} cm (F). "
            f"The pick gives {c(p, 'scout', False)} and {c(p, 'overseer', False)} cm (F).")
    lst = [
        "Pick (DEFAULT): a dynamic solve with damping (5 % at the first mode, friction 0.6, bumpers give back half the crush, "
        "all E): every landing case dropped once, the three worst solved to the height that breaks a joint; glue at 6 MPa (E) "
        "and every printed and glue strength x 1.2 at impact (E). Rods count as surviving, as in your crashes. The "
        "quasi-static form stays as the fast first pass.",
        "Why dynamic: a tilted landing touches one side, pivots and slaps the far side. On the Scout, dropped tail first from "
        "20 cm, the head boom joint reaches 0.95 of its strength in the slap, against 0.42 in the quasi-static model of the "
        "same drop (F, the plot below). Sandia's slapdown study (1991) found the same second hit in tilted cask drops, and "
        "the small-drone drop papers (Zhang 2021, McNeill 2025) use time-step solves.",
        "It agrees with your crashes: quasi-static with breakable rods puts a rod first on both drones; dynamic, no rod "
        "breaks first (F). It also holds against damping, give-back and grass (Scout 18.6 to 22.1 cm, F). It does depend on "
        "the floor's grip (Scout 15.9 cm sliding freely, 104 cm with the foot stuck, F), so one whole-frame drop settles it.",
        "Why glue 6: J-B Weld's own lap shear is 7.2 MPa on steel (P, 2013 sheet); in a printed socket the plastic interface "
        "lets go first, 4 to 8 MPa (E, rule 26). Today's 10 is above the glue's own steel value.",
        "Why x 1.2: printed PETG gains about 5 to 10 % per tenfold faster loading (P, Vidakis 2020); epoxy joints gain 1.5 to "
        "2.2 x at 3 m/s (P, Brugo 2023). 1.2 takes the low end until the node drop coupon measures it.",
        flip("scout"), flip("overseer"),
        "What only a coupon settles: the glue strength in a printed socket, the socket bearing and layer factor, the bumper's "
        "rate factor, and the joint's strength at impact. The pictures below are the coupons. On one built frame, a tilted "
        "drop on the real floor checks the slap, and a tap ring-down measures the damping (the Overseer's side hit on a "
        "corner node moves from 14 to 109 cm across 10 to 2 % damping, F).",
    ]
    lst.append("What it changes: the Scout's height is set by the head boom's whip, so the Scout cage search must score the "
               "head boom on the slap (REDO 7, 11); the Overseer's by the glue in its bottom ring on a tilted landing (4, 18); "
               "the layer factor (8) is the next biggest lever; a soft core mount (3) can only be judged dynamically; the "
               "bumper shape moves either drone by 5 to 7 %, inside the solve's 10 % (5).")
    shp = sheet()
    slap = "duet/results/landing_model_slap.png"
    card = dict(
        title=TITLE, wide=True, text=text,
        headers=["Model", "Scout worst cm (F)", "Overseer worst cm (F)"], rows=rows,
        list=lst,
        svg=(img(slap, "the slap: the Scout's head boom joint through a flat and a tail-first landing", 1000)
             + (img(shp, "the landing model coupons, as printed", 1100) if shp else "")),
        note=("Method, every variant, sources and the coupon plan: duet/LANDING_MODEL.md and duet/results/landing_model_field.md. "
              "Coupons: duet/coupons/landing_model/ (README.md, 12 files, every one passes the solid check). The default model "
              "is unchanged until you switch it: duet/tests/landing.py --model v2."),
    )
    ov = C.get("overnight") or {"lede": "", "groups": []}
    ov["groups"] = [g for g in ov.get("groups", []) if g.get("title") != TITLE]
    ov["groups"].insert(0, card)
    C["overnight"] = ov
    json.dump(C, open(P, "w"), indent=1)
    print("landing model card:", len(rows), "rows; sheet", shp, "; content.json", P)


if __name__ == "__main__":
    main()
