"""add the L2 guard study to the top of the page's overnight block (content.json "overnight"; Spark 4 Dec: "Can we also make sure
the guard for the lidar blocks as little of its viewing range as possible", and SPEC 0: research and a broad field of layouts),
and above it the B7 brace field that followed (4 to 5 Dec: brace B7 behind the L2's field so row 30's nose keeps the landing).

Reads only committed results: duet/results/overseer_l2_guard.json (duet/tests/l2_guard_field.py, every layout; today's nose and the
least blocking ones built and checked), the four pictures from duet/tests/l2_guard_figs.py; duet/results/overseer_l2_brace.json
(the brace field: every layout screened, six built, the pick) and its two pictures from duet/tests/l2_brace_figs.py. Run after the
other content_*.py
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
BRES = "duet/results/overseer_l2_brace.json"
BPNG = dict(field="duet/results/overseer_l2_brace_layouts.png", ba="duet/results/overseer_l2_brace_before_after.png")
BTITLE = "L2 guard: B7 braced behind the view (5 Dec)"
BLAB = {"cs3_lim": "1 B7-CS 3 mm + limiters", "cml6_lim": "2 B7-CML 6 mm + limiters", "cs3.ctf3_lim.t67": "3 CS 3 + CTF 3 + limiters + T67",
        "cs3.ctf6_lim.t67": "4 CS 3 + CTF 6 + limiters + T67", "cs3.ctf3_lim.t67_360_-12": "5 the pick: 3 with NA (360, -12)",
        "cs3.ctf6_lim.t67_360_-12": "6 4 with NA (360, -12)"}
ROW29 = dict(blocked=5.52, g=2353.9, worst=40.5)      # today's (row 29) built numbers, E / M / F, NOTES.md The L2 field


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


def v2s(d):
    s = (d or {}).get("summary") or {}
    f = lambda v: "not governing" if v is None else f"{float(v):.1f}"     # v2 solves only the governing cases dynamically
    return "" if s.get("worst_cm") is None else f'{f(s["worst_cm"])} / {f(s.get("flat_cm"))} / {f(s.get("tilt20_min_cm"))}'


def brace_card():
    fp = os.path.join(ROOT, BRES)
    if not os.path.exists(fp):
        return None
    J = json.load(open(fp)); B = J["built"]; pk = J["pick"]; p = B[pk]
    ok = lambda b: b["worst"] >= 40.5 and b["l2_hz"] >= 100.0
    rows = [[BLAB.get(n, n), f'{b["blocked"]:.2f}', f'{b["mass_asm"]:.1f} ({b["mass_asm"] - ROW29["g"]:+.1f})',
             f'{b["worst"]} / {b["flat"]} / {b["tilt"]} / {b["xb7"]}', f'{b["l2_hz"]}', v2s(b.get("v2")),
             ("passes" + (", the pick" if n == pk else "")) if ok(b) else "fails"] for n, b in B.items()]
    sol = J.get("solid", {}); ch = sol.get("changed", []); core = sol.get("core", [])
    n_pass = sum(1 for r in ch if r["solid"] == "PASS"); core_s = core[0]["solid"] if core else "not run"
    built_in = core_s == "PASS"
    screen = J["screen"]; fams = len({r["family"] for r in screen})
    t29 = v2s(J.get("today_v2"))
    return dict(
        title=BTITLE, wide=True,
        svg=(img(BPNG["ba"], "the nose before and after: row 29 (today), row 30 (B7 unbraced) and the pick (B7 braced back to the core), "
                             "side and top, with the L2's field line", 1130)
             + img(BPNG["field"], "every B7 brace layout screened, by family, and worst landing against the L2 mount's frequency", 1100)),
        text=(f"Found one. B7, the front foot, is now held by three thin 3 mm rods that run back to the core, all outside the L2's view: "
              f"two to the core's side hubs and one up to its top front. With a few joints one socket deeper, the drone survives a "
              f"landing from {p['worst']} cm (today {ROW29['worst']}, row 30 unbraced 35.2; F) while the guard blocks "
              f"{p['blocked']:.2f} % of the L2's view (today {ROW29['blocked']}, E). The L2 mount stays at {p['l2_hz']} Hz (F). It costs "
              f"{p['mass_asm'] - ROW29['g']:+.1f} g (M). I screened {len(screen)} layouts in {fams} families and built {len(B)} whole. "
              + ("It is in the build as row 31." if built_in else
                 "Every changed print passes the solid check except the core, which this box could not check (out of memory), "
                 "so row 31 is written but stays off until the core passes.")),
        headers=["Built", "Blocked % (E)", "Mass g (M)", "Landing worst / flat / tilt / front foot cm (F, today's model)", "L2 Hz (F)",
                 "Landing v2 worst / flat / tilt cm (F)", "Result"],
        rows=rows,
        list=[
            "Why it works: a node held only by members in one plane folds out of it. B7 sat on the straight front rim with one rod "
            "behind it; the rods back to the core give it a third direction. 3 mm, not 6: a stiff tie breaks the core's side hub first.",
            "What did not work: B7 to the side rim (30 cm, F), to the core's front corners (9.7), to the camera nodes in 3 mm (11.1), "
            "to the rear pods (crosses another rod), lower triangles (inside 2 mm of parts), a bigger B7 node (no change), deeper "
            "sockets alone (36.5). The camera-node brace in 6 mm passes too, but is heavier.",
            f"The landing model v2 (dynamic with damping) on the finalists: today {t29 or 'not run'} cm worst / flat / tilt, the "
            "brace's rows in the table. The brace does not move v2's worst: on both it is the bottom ring's glue at B7 (B7-B0, "
            "B6-B7 pull out on a 20 deg tilt), next in line for the bottom ring work, not for the guard.",
            "The 20 deg tilt case is touchy in today's model: the same tilt reads 126 cm on the pick and 30 cm on build 6, which only "
            "swaps the top rod to 6 mm. The v2 model and a coupon settle it.",
            f"Solid check: {n_pass} of {len(ch)} changed prints PASS; the core: {core_s}.",
            "DEFAULTs, to redo: today's nose length (the camera-node brace passes with the nose 40 mm longer at 2.64 %, E); the deeper "
            "flat-drop joint kept (+1.9 g); the lighter top rod (100.2 against 100.9 Hz).",
            "Only a test can settle: a B7 coupon with its brace stubs loaded as the front foot hit, and pull-out coupons for the "
            "deeper roof sockets.",
        ],
        note="Method, every layout, sources and per-case numbers: duet/overseer/NOTES.md, The L2 field, The B7 brace field. "
             "Data: duet/results/overseer_l2_brace.json. Pictures: duet/tests/l2_brace_figs.py. Row 31 in duet/overseer/design.py.")


def main():
    C = json.load(open(P))
    ov = C.get("overnight") or {"lede": "", "groups": []}
    ov["groups"] = [g for g in ov.get("groups", []) if str(g.get("title", "")) not in (TITLE, BTITLE)]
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
    bc = brace_card()
    ov["groups"][0:0] = [bc, card] if bc else [card]
    C["overnight"] = ov
    json.dump(C, open(P, "w"), indent=1)
    print("l2 card:", len(rows), "rows;", card["text"][:160])


if __name__ == "__main__":
    main()
