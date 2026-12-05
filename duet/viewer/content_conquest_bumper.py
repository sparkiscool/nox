"""add the card "Conquest side bumper (5 Dec)" at the top of content.json "overnight": pictures only.

The left side bumper of the Conquest (the right one is its mirror) floating on eight RC oil shocks with two anti-tilt bars,
over a placeholder core, the shell pressed on its shocks for each hit direction (stroke drawn), and the held corner the bars
fixed (v3). Reads only committed pictures in
duet/conquest/side_bumper/pics (written by duet/conquest/side_bumper/bumper.py); method, numbers and sources:
duet/conquest/side_bumper/NOTES.md. Pictures go in as JPEG to keep content.json small.

    python3 duet/viewer/content_conquest_bumper.py [repo root, default /home/user/nox]
"""
import base64, html, io, json, os, sys

ROOT = sys.argv[1] if len(sys.argv) > 1 else "/home/user/nox"
P = os.path.join(ROOT, "duet/viewer/content.json")
PICS = os.path.join(ROOT, "duet/conquest/side_bumper/pics")
TITLE = "Conquest side bumper (5 Dec)"

ORDER = [("bumper_iso.png", "the left side bumper on its eight RC oil shocks and two anti-tilt bars over the placeholder core, the right bumper in grey", 1200),
         ("bumper_legs.png", "the eight shocks seen from below: a pair pushing in and a pair pushing out, each upper and lower, front and rear", 1000),
         ("bars.png", "one anti-tilt bar close up: a music wire torsion bar whose drop links tie the upper and lower inner shocks' nodes", 1100),
         ("held_corner.png", "150 N held on a corner: without the bars a shock sits on its stop; with them it uses 59 % of its stroke", 1300),
         ("hit_centre.png", "straight in at the centre: the shell on its shocks, stroke drawn", 1300),
         ("hit_front_top_corner.png", "off centre, front top corner: stroke and tilt", 1300),
         ("hit_front_bottom_corner.png", "off centre, front bottom corner: stroke and tilt", 1300),
         ("hit_glancing_30_deg_aft.png", "glancing 30 deg to the face, sliding aft: the shell shears along the face", 1300),
         ("hit_glancing_30_deg_down.png", "glancing 30 deg to the face, sliding down", 1300),
         ("hit_steep_15_deg_aft.png", "steep, 15 deg to the face, sliding aft", 1300),
         ("hit_top_edge.png", "top edge hit", 1300),
         ("hit_bottom_edge.png", "bottom edge hit", 1300),
         ("mounts.png", "five ways to hang the shell, from behind: car A-arm, shock fans, six shocks, the eight-shock pick, grommets", 1300)]
# on the page: the bumper and the five mounts only; the hit pictures carry numbers in their captions (Spark 4 Dec: "no data just
# visuals") and the press view next to this card shows every hit live; the pictures stay in pics/ and NOTES.md
SHOW = ("bumper_iso.png", "mounts.png")
ORDER = [o for o in ORDER if o[0] in SHOW]


def img(name, alt, w):
    fp = os.path.join(PICS, name)
    if not os.path.exists(fp):
        return ""
    from PIL import Image
    im = Image.open(fp).convert("RGB")
    buf = io.BytesIO(); im.save(buf, "JPEG", quality=82, optimize=True)
    u = "data:image/jpeg;base64," + base64.b64encode(buf.getvalue()).decode()
    return (f'<figure style="margin:4px 0"><img src="{u}" alt="{html.escape(alt)}" style="width:100%;max-width:{w}px;height:auto;'
            f'display:block;margin:0 auto;background:#fff;border-radius:6px"></figure>')


def main():
    C = json.load(open(P))
    ov = C.setdefault("overnight", dict(lede="", groups=[]))
    ov["groups"] = [g for g in ov.get("groups", []) if g.get("title") != TITLE]
    pics = "".join(img(n, a, w) for n, a, w in ORDER)
    g = dict(title=TITLE, wide=True, svg=pics)
    ov["groups"].insert(0, g)
    C["overnight"] = ov
    json.dump(C, open(P, "w"), indent=1)
    print("conquest bumper card written:", len(json.dumps(g)) // 1024, "kB")


if __name__ == "__main__":
    main()
