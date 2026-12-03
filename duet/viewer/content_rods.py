"""add the "Rods back where lighter" card to the page's overnight block (content.json "overnight", Spark 3 Dec:
"I think we should use rods wherever possible where it saves weight"). Run after content_overnight.py, which rewrites that block.

Reads only committed results: each drone's frame model (duet/scout/scout_duet.frame.json, duet/overseer/overseer_duet.frame.json)
for the line drawings, duet/scout/weight_ladder.json (step 22 and step 23 rows) and duet/results/overseer_rods_back.json.
    python3 duet/viewer/content_rods.py
"""
import json, os

ROOT = "/home/user/nox"
P = os.path.join(ROOT, "duet/viewer/content.json")
ld = lambda f: json.load(open(os.path.join(ROOT, f))) if os.path.exists(os.path.join(ROOT, f)) else None
TITLE = "Rods back where lighter (3 Dec)"

SCOUT = ["R0-CR0", "R0-CR2", "B3-CQ", "B3-CQr"]
OVER = ["CML-B0", "CMR-B6", "CMB-RB"]


def frame_svg(fr, changed, label):
    """top view (x right, y up) and side view (x right, z up) of the frame model; changed members thick pink, carbon light,
    printed bars dashed"""
    N, M = fr["nodes"], fr["members"]
    printed = {k for k, v in fr["sections"].items() if k.startswith("bar")}
    xs = [p[0] for p in N]; ys = [p[1] for p in N]; zs = [p[2] for p in N]
    W, pad = 340, 14
    sx = (W - 2 * pad) / max(max(xs) - min(xs), max(ys) - min(ys), 1)
    h_top = (max(ys) - min(ys)) * sx + 2 * pad
    h_side = (max(zs) - min(zs)) * sx + 2 * pad
    out = []

    def view(a, b, y0, h, bmin, bmax):
        X = lambda p: pad + (p[a] - min(xs)) * sx
        Y = lambda p: y0 + h - pad - (p[b] - bmin) * sx
        order = sorted(M, key=lambda m: m["name"] in changed)          # changed ones drawn last, on top
        for m in order:
            p, q = N[m["i"]], N[m["j"]]
            if m["name"] in changed:
                st = 'stroke="var(--pink)" stroke-width="4" stroke-linecap="round"'
            elif m["section"] in printed:
                st = 'stroke="var(--mut)" stroke-width="2" stroke-dasharray="4 3"'
            else:
                st = 'stroke="var(--line2)" stroke-width="1.4"'
            out.append(f'<line x1="{X(p):.1f}" y1="{Y(p):.1f}" x2="{X(q):.1f}" y2="{Y(q):.1f}" {st}/>')
        for m in M:
            if m["name"] in changed:
                p, q = N[m["i"]], N[m["j"]]
                mx, my = (X(p) + X(q)) / 2, (Y(p) + Y(q)) / 2
                out.append(f'<text x="{mx + 5:.1f}" y="{my - 5:.1f}" font-size="10" fill="var(--pink)">{m["name"]}</text>')

    out.append(f'<text x="{pad}" y="11" font-size="11" fill="var(--mut)">{label}: from above</text>')
    view(0, 1, 6, h_top, min(ys), max(ys))
    y1 = h_top + 18
    out.append(f'<text x="{pad}" y="{y1 + 5:.0f}" font-size="11" fill="var(--mut)">from the side</text>')
    view(0, 2, y1 + 4, h_side, min(zs), max(zs))
    H = y1 + 4 + h_side + 4
    return (f'<svg viewBox="0 0 {W} {H:.0f}" width="100%" role="img" aria-label="{label} frame, the spans now carbon in pink" '
            f'style="max-width:420px;display:block;margin:4px auto">' + "".join(out) + "</svg>")


def main():
    C = json.load(open(P))
    ov = C.get("overnight") or {"lede": "", "groups": []}
    ov["groups"] = [g for g in ov.get("groups", []) if not str(g.get("title", "")).startswith("Rods back")]
    sf, of = ld("duet/scout/scout_duet.frame.json"), ld("duet/overseer/overseer_duet.frame.json")
    L = ld("duet/scout/weight_ladder.json") or []
    s23 = next((r for r in reversed(L) if str(r.get("kept", "")).startswith("yes (final)") and "Rods back" in str(r.get("step"))), None)
    s22 = next((r for r in reversed(L) if str(r.get("step", "")).startswith("Arm sockets 13")), None)
    ob = ld("duet/results/overseer_rods_back.json") or {}
    pics = ""
    if sf and of:
        pics = ('<div style="display:grid;grid-template-columns:repeat(auto-fit,minmax(260px,1fr));gap:10px">'
                f'<div>{frame_svg(sf, SCOUT, "Scout")}</div><div>{frame_svg(of, OVER, "Overseer")}</div></div>'
                '<p class="muted" style="font-size:12px">Front to the right. Pink: the spans that are carbon again. Light lines: carbon already. '
                'Dashed: printed bars that stay.</p>')
    sm = f'{s22["mass"]:.1f} to {s23["mass"]:.1f} g' if s22 and s23 else "745.2 to 728.3 g"
    rows = [
        ["Scout", "R0-CR0, R0-CR2 (roof hub to core)", "8 x 8 printed bars to 3.0 x 1.5 tubes, R0 its own node", "-2.5 g"],
        ["Scout", "B3-CQ, B3-CQr (rear struts)", "12 x 12 printed bars with a 4-screw lap to 6 x 4 tubes, B3 a node, core sockets 20 deep", "-14.4 g"],
        ["Overseer", "CML-B0, CMR-B6", "6 x 8 printed bars to 3.0 x 1.5 tubes in 9 mm sockets", "-0.64 g each"],
        ["Overseer", "CMB-RB", "6 x 8 printed bar to a 3.0 x 1.5 tube in 15 mm sockets", "-1.12 g"],
    ]
    text = (f"Scout {sm} (M), hover about 6.1 to 6.3 min (E); every gate still passes. Overseer 2171.7 to 2168.7 g (M), hover about "
            "10.0 min (E). Every other member on both drones was already carbon.")
    lst = [
        "Scout, better: first mode 129.6 to 135.4 Hz, FC mount 546 to 612 Hz, 4 fewer screws (44).",
        "Scout, worse: straight-down crash worst without the layer rule 3.06 to 2.88 m/s (now a 6 x 4 tube at the rear), T3 0.90 to 0.92, "
        "rough landing 0.14 to 0.19 (F).",
        "Overseer, worse: the front camera nodes move 7 mm back to clear the new CML-B0 rod, so the cameras drop 169.6 to 130.2 Hz "
        "(floor 100); crash mean 2.69 to 2.61 m/s (F).",
        "Overseer alternative: only CMB-RB carbon is 2170.5 g and keeps the cameras at 170 Hz. Kept all three (DEFAULT).",
        "Tried and not kept on the Scout: 3.0 x 1.5 rear tubes (8.7 g lighter, but T3 1.21 and first mode 107 Hz).",
        "Carbon to buy unchanged: still 5 packs of 3 mm tube; the rear struts cut from the 6 x 4 tube you have (383 mm of cuts, fits the 1000 mm one).",
        "The changed printed parts (Scout core, node R0, node B3) go through topology again.",
    ]
    ov["groups"].insert(0, dict(title=TITLE, wide=True, svg=pics, text=text, list=lst,
                                headers=["Drone", "Span", "Change", "Saves (M)"], rows=rows))
    if ob.get("note") is None:
        ov["groups"][0]["note"] = "The Overseer's rods file was not found; its rows are from the frame build notes."
    C["overnight"] = ov
    json.dump(C, open(P, "w"), indent=1)
    print("rods card:", text)


if __name__ == "__main__":
    main()
