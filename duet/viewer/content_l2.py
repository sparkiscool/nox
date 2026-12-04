"""add the L2 guard study to the top of the page's overnight block (content.json "overnight"; Spark 4 Dec: "Can we also make sure
the guard for the lidar blocks as little of its viewing range as possible", and SPEC 0: research and a broad field of layouts).

Reads only committed results: duet/results/overseer_l2_guard.json (duet/tests/l2_guard_field.py, every layout; today's nose and the
least blocking ones built and checked), the four pictures from duet/tests/l2_guard_figs.py. Run after the other content_*.py
(it inserts at the top).
    python3 duet/viewer/content_l2.py
"""
import base64, io, json, os
from PIL import Image

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
P = os.path.join(ROOT, "duet/viewer/content.json")
RES = "duet/results/overseer_l2_guard.json"
PNG = dict(before="duet/results/overseer_l2_field_row29.png", after="duet/results/overseer_l2_field_row30.png",
           side="duet/results/overseer_l2_guard_side.png", field="duet/results/overseer_l2_guard_layouts.png")
TITLE = "L2 guard: least blocking (4 Dec)"


def img(path, alt, w):
    fp = os.path.join(ROOT, path)
    if not os.path.exists(fp):
        return ""
    buf = io.BytesIO()                       # a 64-colour palette keeps each picture small on the page (PIL only)
    Image.open(fp).convert("RGB").quantize(colors=64, method=Image.Quantize.MEDIANCUT).save(buf, "PNG", optimize=True)
    u = "data:image/png;base64," + base64.b64encode(buf.getvalue()).decode()
    return (f'<figure style="margin:4px 0"><img src="{u}" alt="{alt}" style="width:100%;max-width:{w}px;height:auto;display:block;'
            f'margin:0 auto;background:#fff;border-radius:6px"></figure>')


def two(a, b, alt_a, alt_b, w):
    cells = "".join(f'<div style="flex:1;min-width:260px">{x}</div>' for x in (img(a, alt_a, w), img(b, alt_b, w)))
    return f'<div style="display:flex;flex-wrap:wrap;gap:6px">{cells}</div>'


def f1(v):
    return "" if v is None else f"{float(v):.1f}"


def mm(v):
    return "none" if v is None else f"{float(v):+.0f}"


def members(b):
    return ", ".join(f"{k} {v:.2f}" for k, v in b["by_member"].items())


def main():
    C = json.load(open(P))
    ov = C.get("overnight") or {"lede": "", "groups": []}
    ov["groups"] = [g for g in ov.get("groups", []) if str(g.get("title", "")) != TITLE]
    J = json.load(open(os.path.join(ROOT, RES)))
    b0, b1 = J["built"]["row29"], J["built"][J["flag_key"]]
    rows = [[r["layout"], f'{r["blocked"]:.2f}', f1(r.get("d_g")), mm(r.get("nose_mm")), f1(r.get("apex_deg")),
             r.get("landing", ""), r.get("verdict", "")] for r in J["table"]]
    lw = lambda b: f'{b["landing_worst_cm"]:.1f} / {b["landing_flat_cm"]:.1f} / {b["landing_tilt_cm"]:.1f}'
    n_built = sum(1 for r in J["table"] if r.get("landing"))
    card = dict(
        title=TITLE, wide=True,
        svg=(two(PNG["before"], PNG["after"], "the L2's field seen from the L2, today: every blocking member drawn and named",
                 "the L2's field seen from the L2, the least blocking guard (row 30), same style", 560)
             + img(PNG["side"], "the nose from the side, today and row 30, with the L2's field shaded", 1130)
             + img(PNG["field"], "every guard layout tested, by family, on the blocked share axis", 1100)),
        text=(f"Today's nose stays. It blocks {b0['blocked_pct']:.2f} % of the L2's view (E), and no guard that blocks less kept the "
              f"drone's landing. I screened {len(J['layouts'])} layouts in 7 families on this frame, then built {n_built - 1} "
              f"of them whole and ran every check. The least blocking guard that keeps the L2 inside the cage takes out the rod NA-B7, "
              f"the biggest single blocker: {b1['blocked_pct']:.2f} % (E). But the drone then survives a landing from "
              f"{b1['landing_worst_cm']:.1f} cm instead of {b0['landing_worst_cm']:.1f} (F), because NA-B7 also stiffens the front foot "
              f"B7. It is in the build as row 30, switched off, ready for when B7 is braced another way."),
        headers=["Layout", "Blocked % (E)", "g (M built, E screen)", "Nose longer mm (C)", "Nose touches at deg (E)",
                 "Landing worst / flat / tilt cm (F)", "Result"],
        rows=rows,
        list=[
            f"By member (E): today {members(b0)}. Row 30 {members(b1)}.",
            f"Landing (F): today {lw(b0)}, row 30 {lw(b1)}; its worst case is a 35 g hit on the front foot alone. The L2 mount "
            f"{b0['l2_hz']:.1f} Hz today, {b1['l2_hz']:.1f} Hz in row 30 (F, frame model's first mode with the L2's mass, "
            f"run_struct T5); without the back rod B7-CF it read {J['built']['B2 (360,-20)']['l2_hz']:.1f}. Both: cage first "
            f"{b1['cage_first_mm']:.2f} mm ({b1['cage_first_part']}), the L2 inside the cage by {b0['l2_inside_mm']:.1f} mm today and "
            f"{b1['l2_inside_mm']:.1f} in row 30, shell closed, mirror exact (C).",
            f"Keeping NA where it is and only taking NA-B7 out (with B7-CF): "
            f"{J['built']['B2 (360,-34) + B7-CF']['blocked_pct']:.2f} % (E), landing {lw(J['built']['B2 (360,-34) + B7-CF'])} cm (F). "
            "The flat drop and the front foot hit need NA-B7, so the next try is another brace on B7 that stays out of the view.",
            "What others do: Unitree's L2 manual (2024) says not to block its view at all, not even with clear glass, and leaves the "
            "guard to the user. Flyability's Elios 3 (2022, an Ouster lidar, mounted on top in 2023) publishes no figure for what its "
            "cage hides. A lidar guard patent for robots (Brain Corp, 2025) allows 10 to 20 % blocked with thin teeth. Ouster (2026) "
            "shows a speck smaller than the beam dims a point but does not remove it. Ground robots (Spot, 2023; MARBLE, 2023) put "
            "the lidar on a mast with nothing in its view.",
            f"DEFAULTs, to redo: the nose may touch the ground no sooner than today (35.5 deg, E); the drone keeps today's length "
            f"(NA 40 mm further forward reads {J['alternative']['blocked']:.2f} %, E, screen only); the L2 stays inside the cage "
            f"(your 3 Dec rule). With no nose at all the L2 sees everything but sticks {abs(J['no_nose_l2_mm']):.0f} mm out of the cage.",
            "Only a test can settle: what a 3 mm rod really costs the L2 (the model counts every ray that meets it as lost; the window "
            "is wider than the rod, so it may only dim). Bench test, no print: the L2 with one 3 mm carbon rod across its view at 100 "
            "and 200 mm, points counted with and without.",
        ],
        note="Method, every layout and the sources: duet/overseer/NOTES.md, The L2 field. Tools: duet/tests/l2_guard_field.py, "
             "duet/tests/l2_members.py, duet/tests/l2_guard_figs.py. Row 30 in duet/overseer/design.py (kept \"no\"; set it to "
             "yes to build it).")
    ov["groups"][0:0] = [card]
    C["overnight"] = ov
    json.dump(C, open(P, "w"), indent=1)
    print("l2 card:", len(rows), "rows;", card["text"][:160])


if __name__ == "__main__":
    main()
