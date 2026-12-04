"""add the card "Bumper shape and infill: which crushes best (4 Dec)" at the top of content.json "overnight" (shown in the
bumpers band, build.py BUMP).

Spark (4 Dec): "Can we confirm the I fill is optimal it Dosent look like the best compression"; "We need to stop comps comparing
one or two structures ... This includes the shape of the bumpers as well". Reads only committed results: duet/bumpers/runs/v3/
pick.json and its pictures (duet/bumpers/v3study.py report). Method, field and sources: duet/bumpers/STUDY.md, "Shape and
infill study (4 Dec)".

    python3 duet/viewer/content_infill.py [repo root, default /home/user/nox]
"""
import base64, html, json, os, sys

ROOT = sys.argv[1] if len(sys.argv) > 1 else "/home/user/nox"
P = os.path.join(ROOT, "duet/viewer/content.json")
RUN = os.path.join(ROOT, "duet/bumpers/runs/v3")
TITLE = "Bumper shape and infill: which crushes best (4 Dec)"


def img(name, alt, w):
    fp = os.path.join(RUN, name)
    if not os.path.exists(fp):
        return ""
    u = "data:image/png;base64," + base64.b64encode(open(fp, "rb").read()).decode()
    return (f'<figure style="margin:4px 0"><img src="{u}" alt="{html.escape(alt)}" style="width:100%;max-width:{w}px;height:auto;'
            f'display:block;margin:0 auto;background:#fff;border-radius:6px"></figure>')


HEAD = ["Part", "Shape and pattern", "Infill", "TPU g (E)", "J per g below the failure force (E)", "Peak / plateau (E)",
        "Landing or crash worst, cm (F)"]


def row(part, r, star=False):
    lab = r["label"] + (" (fails the solid check as drawn)" if str(r.get("gate", "")).startswith("FAIL") else "")
    return [part + (" (pick)" if star else ""), lab, f"{round(100 * r['rho'])} %", f"{r['g_tpu']:.2f}", f"{r['J_per_g']:.2f}",
            f"{r['pk_pl']:.2f}", f"{r['worst_cm']:.0f}"]


def table_html(rows):
    th = "".join(f'<th scope="col">{html.escape(h)}</th>' for h in HEAD)
    tb = "".join("<tr>" + "".join(f'<td data-l="{html.escape(HEAD[i])}">' + (f"<b>{html.escape(str(c))}</b>" if i == 0 else html.escape(str(c)))
                                  + "</td>" for i, c in enumerate(r)) + "</tr>" for r in rows)
    return f'<div class="scroll"><table class="up stack"><thead><tr>{th}</tr></thead><tbody>{tb}</tbody></table></div>'


def drone_rows(K, drone):
    out = []
    for p in K["parts"]:
        if p["drone"] != drone:
            continue
        nm = "foot" if p["role"] == "B" else "top"
        out.append(row(f"{nm}, today", p["today"]))
        for r in p["finalists"][:3]:
            out.append(row(nm, r, star=(r["label"] == p["pick"]["label"])))
        if p["pick"]["label"] not in [r["label"] for r in p["finalists"][:3]] and p["pick"]["label"] != p["today"]["label"]:
            out.append(row(nm, p["pick"], star=True))
    return out


def main():
    K = json.load(open(os.path.join(RUN, "pick.json")))
    C = json.load(open(P))
    ov = C.setdefault("overnight", dict(lede="", groups=[]))
    ov["groups"] = [g for g in ov.get("groups", []) if g.get("title") != TITLE]
    pics = (f'<p style="margin:2px 0 8px"><b>{html.escape(K["one_line"])}</b></p>'
            + img("field.png", "every shape against every infill pattern, at its best density, for each bumper", 980)
            + img("crush_scout.png", "Scout: force against crush for the finalists, the frame's failure force across", 900)
            + img("crush_overseer.png", "Overseer: force against crush for the finalists, the frame's failure force across", 900)
            + img("sections.png", "the finalists cut through the axis", 900)
            + '<p style="margin:8px 0 2px"><b>Scout</b></p>' + table_html(drone_rows(K, "scout"))
            + '<p style="margin:8px 0 2px"><b>Overseer</b></p>' + table_html(drone_rows(K, "overseer")))
    g = dict(title=TITLE, wide=True, svg=pics, text=K["sure"], list=K["coupons_short"], note=K["note"])
    ov["groups"].insert(0, g)
    C["overnight"] = ov
    json.dump(C, open(P, "w"), indent=1)
    print("infill card written:", len(json.dumps(g)) // 1024, "kB")


if __name__ == "__main__":
    main()
