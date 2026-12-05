"""add the card "Overseer V2: the best TPU shock absorption (5 Dec)" at the top of content.json "overnight".

Spark (4 Dec): "the overseer v2 is the one with the tpu shock absorbtion so keep working on that one with the most optimal design";
"too much fucking data on that page no data just visuals". Pictures and two short lines, no tables. Reads only committed results:
duet/results/overseer_v2_tpu_field.json ("page_lines") and duet/overseer/tpu2_pics/ (duet/overseer/tpu2_pics.py). Method,
field and sources: duet/overseer/TPU_V2.md.

    python3 duet/viewer/content_tpu_v2.py [repo root, default this file's repo]
"""
import base64, html, json, os, sys

ROOT = sys.argv[1] if len(sys.argv) > 1 else os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
P = os.path.join(ROOT, "duet/viewer/content.json")
PICS = os.path.join(ROOT, "duet/overseer/tpu2_pics")
FIELD = os.path.join(ROOT, "duet/results/overseer_v2_tpu_field.json")
TITLE = "Overseer V2: the best TPU shock absorption (5 Dec)"


def img(name, alt, w):
    fp = os.path.join(PICS, name)
    if not os.path.exists(fp):
        return ""
    u = "data:image/png;base64," + base64.b64encode(open(fp, "rb").read()).decode()
    return (f'<figure style="margin:4px 0"><img src="{u}" alt="{html.escape(alt)}" style="width:100%;max-width:{w}px;height:auto;'
            f'display:block;margin:0 auto;background:#fff;border-radius:6px"></figure>')


def main():
    J = json.load(open(FIELD))
    lines = (J.get("page_lines") or [])[:2]
    C = json.load(open(P))
    ov = C.setdefault("overnight", dict(lede="", groups=[]))
    ov["groups"] = [g for g in ov.get("groups", []) if g.get("title") != TITLE]
    pics = (img("on_node.png", "the pick's foot in place on its node, beside today's, the ground under each", 1100)
            + img("print_files.png", "the pick's print files, as printed and cut through", 1100)
            + img("before_after.png", "the Overseer from the side, today's feet and the pick's", 1100)
            + img("field.png", "every option tried: safe drop height against the drone's weight, the pick ringed", 1100)
            + img("curves.png", "how each foot pushes back as it crushes", 900)
            + img("coupons.png", "the drop coupons to print", 1100))
    g = dict(title=TITLE, wide=True, svg=pics, text=lines[0] if lines else "", list=lines[1:], note="")
    ov["groups"].insert(0, g)
    C["overnight"] = ov
    json.dump(C, open(P, "w"), indent=1)
    print("TPU V2 card written:", len(json.dumps(g)) // 1024, "kB")


if __name__ == "__main__":
    main()
