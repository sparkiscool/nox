"""The rod assembly check's page (duet/overseer/rod_assembly.py): one HTML file with inline SVG, no scripts or libraries.
An orthographic view from the front right, above (x nose, y left, z up): the whole frame coloured by each rod's status, then one
panel per glue-up (what is in place light, the glue-up's parts and rods dark with their step numbers and move arrows, problem
rods red), then the steps, the problem rods with their fixes, and where each electronics item goes in."""
import html
import numpy as np

CAM = np.array([1.0, -1.25, 0.85])


def _view():
    c = CAM / np.linalg.norm(CAM); f = -c
    right = np.cross(f, [0.0, 0.0, 1.0]); right /= np.linalg.norm(right)
    up = np.cross(right, f)
    return right, up, c


def _proj(p, right, up):
    p = np.asarray(p, float)
    return float(p @ right), float(-(p @ up))


def _fit(pts, w, h, pad=18):
    pts = np.asarray(pts)
    lo, hi = pts.min(0), pts.max(0)
    s = min((w - 2 * pad) / max(hi[0] - lo[0], 1), (h - 2 * pad) / max(hi[1] - lo[1], 1))
    ox = pad + ((w - 2 * pad) - s * (hi[0] - lo[0])) / 2 - s * lo[0]
    oy = pad + ((h - 2 * pad) - s * (hi[1] - lo[1])) / 2 - s * lo[1]
    return lambda q: (ox + s * q[0], oy + s * q[1])


def _esc(s):
    return html.escape(str(s))


def _scene(res, model):
    """rods (two ends' node centres, status) and parts (a label point) in 3D"""
    rods = model["rods"]
    rr = {r["rod"]: r for r in res["rods"]}
    P = model["P"]
    segs = []
    for r in rods:
        segs.append(dict(name=r["name"], a=r["ends"][0]["F"] - r["ends"][0]["u"] * 3, b=r["ends"][1]["F"] - r["ends"][1]["u"] * 3,
                         w=2.6 if r["d_out"] > 4 else 1.4, status=rr[r["name"]]["status"], redesign=r["redesign"],
                         parts=(r["ends"][0]["part"], r["ends"][1]["part"])))
    labels = {}
    for p in res["order"]:
        t = P[p]["t"]
        labels[p] = np.asarray(t.bounds, float).mean(0) if p in ("core", "head mount", "pack carrier", "pack rear stop") else None
    for r in rods:
        for e in r["ends"]:
            if labels.get(e["part"]) is None:
                labels[e["part"]] = None
    node_pt = {}
    for r in rods:
        for e in r["ends"]:
            node_pt.setdefault(e["part"], []).append(e["F"] - e["u"] * 4)
    for p in labels:
        if labels[p] is None:
            labels[p] = np.mean(node_pt[p], 0)
    return segs, labels


def _short(p):
    return (p.replace("node ", "").replace("motor pod ", "pod ").replace("head mount", "head").replace("pack carrier", "carrier")
            .replace("pack rear stop", "rear stop"))


def svg_frame(res, model, w=860, h=520, focus=None, before=None, steps_here=None, moves=None, title=""):
    right, up, c = _view()
    segs, labels = _scene(res, model)
    pts = [_proj(s["a"], right, up) for s in segs] + [_proj(s["b"], right, up) for s in segs]
    T = _fit(pts, w, h)
    step_of = {p: k + 1 for k, p in enumerate(res["order"])}
    out = [f'<svg viewBox="0 0 {w} {h}" role="img" aria-label="{_esc(title)}" class="frame">']
    depth = lambda s: -float(((s["a"] + s["b"]) / 2) @ c)
    for s in sorted(segs, key=depth):
        x1, y1 = T(_proj(s["a"], right, up)); x2, y2 = T(_proj(s["b"], right, up))
        if focus is None:
            cls = {"problem": "r-bad", "bend": "r-bend", "clean": "r-ok"}[s["status"]]
            if s["redesign"] and s["status"] != "problem":
                cls += " r-red"
            elif s["redesign"]:
                cls += " r-redbad"
        else:
            done_before = all(p in before for p in s["parts"])
            now = all(p in before or p in focus for p in s["parts"]) and not done_before
            if s["status"] == "problem" and (now or done_before):
                cls = "r-bad" if now else "r-bad r-faint"
            elif now:
                cls = "r-now" + (" r-nowbend" if s["status"] == "bend" else "")
            elif done_before:
                cls = "r-ghost"
            else:
                cls = "r-none"
        out.append(f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" class="{cls}" stroke-width="{s["w"]}"/>')
    for p, q in labels.items():
        x, y = T(_proj(q, right, up))
        if focus is None:
            cls = "n-red" if p in res["redesign_area"] else "n-ok"
            out.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="9.5" class="{cls}"/>')
            out.append(f'<text x="{x:.1f}" y="{y + 3.6:.1f}" class="n-num">{step_of[p]}</text>')
            out.append(f'<text x="{x + 12:.1f}" y="{y - 8:.1f}" class="n-lab">{_esc(_short(p))}</text>')
        else:
            if p in focus:
                if moves and moves.get(p) is not None:
                    m = np.asarray(moves[p], float)
                    x0, y0 = T(_proj(q - m * 55, right, up))
                    out.append(f'<line x1="{x0:.1f}" y1="{y0:.1f}" x2="{x:.1f}" y2="{y:.1f}" class="arrow" marker-end="url(#ah)"/>')
                out.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="10" class="n-now"/>')
                out.append(f'<text x="{x:.1f}" y="{y + 3.6:.1f}" class="n-numnow">{step_of[p]}</text>')
                out.append(f'<text x="{x + 12:.1f}" y="{y - 9:.1f}" class="n-lab">{_esc(_short(p))}</text>')
            elif p in before:
                out.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="4" class="n-ghost"/>')
    out.append('<defs><marker id="ah" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse">'
               '<path d="M0,0 L10,5 L0,10 z" class="arrowhead"/></marker></defs>')
    out.append("</svg>")
    return "".join(out)


CSS = """
:root{--bg:#fbfaf7;--fg:#1d1d1b;--muted:#6b6a66;--line:#d9d6cf;--card:#ffffff;--ok:#3d3d3a;--ghost:#cfccc4;--bad:#d12f2f;
--bend:#d9822b;--red:#b58b00;--now:#1f5fbf;--nowbend:#d9822b;--chip:#efece6}
@media (prefers-color-scheme: dark){:root:not([data-theme="light"]){--bg:#161615;--fg:#ecebe7;--muted:#a3a19b;--line:#34332f;--card:#1f1f1d;
--ok:#d8d6d0;--ghost:#4a4945;--bad:#ff5c5c;--bend:#f0a050;--red:#e0b83a;--now:#6aa6ff;--nowbend:#f0a050;--chip:#2a2927}}
:root[data-theme="dark"]{--bg:#161615;--fg:#ecebe7;--muted:#a3a19b;--line:#34332f;--card:#1f1f1d;--ok:#d8d6d0;--ghost:#4a4945;--bad:#ff5c5c;
--bend:#f0a050;--red:#e0b83a;--now:#6aa6ff;--nowbend:#f0a050;--chip:#2a2927}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--fg);font:15px/1.5 system-ui,-apple-system,Segoe UI,Roboto,sans-serif}
main{max-width:1080px;margin:0 auto;padding:24px 16px 64px}h1{font-size:26px;margin:0 0 4px}h2{font-size:19px;margin:34px 0 8px}
h3{font-size:15px;margin:0 0 4px}p{margin:6px 0}.muted{color:var(--muted)}.card{background:var(--card);border:1px solid var(--line);
border-radius:10px;padding:12px}.grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(320px,1fr));gap:12px}
svg.frame{width:100%;height:auto;display:block}.legend{display:flex;flex-wrap:wrap;gap:14px;font-size:13px;color:var(--muted);margin:6px 0}
.legend i{display:inline-block;width:22px;height:0;border-top:3px solid;vertical-align:middle;margin-right:6px}
table{border-collapse:collapse;width:100%;font-size:13px}th,td{text-align:left;padding:5px 6px;border-bottom:1px solid var(--line);vertical-align:top}
th{color:var(--muted);font-weight:600}.tbl{overflow-x:auto}.bad{color:var(--bad);font-weight:600}.tag{display:inline-block;background:var(--chip);
border-radius:6px;padding:0 6px;font-size:12px;margin:1px 2px 1px 0}.kpis{display:flex;flex-wrap:wrap;gap:10px;margin:12px 0}
.kpi{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:8px 14px}.kpi b{font-size:22px;display:block}
line.r-ok{stroke:var(--ok)}line.r-bend{stroke:var(--bend)}line.r-bad{stroke:var(--bad);stroke-width:3.2}line.r-red{stroke-dasharray:6 4}
line.r-redbad{stroke-dasharray:6 4}line.r-ghost{stroke:var(--ghost)}line.r-none{stroke:var(--ghost);opacity:.25;stroke-dasharray:2 4}
line.r-now{stroke:var(--now);stroke-width:2.6}line.r-nowbend{stroke:var(--nowbend)}line.r-faint{opacity:.45}
circle.n-ok{fill:var(--card);stroke:var(--ok);stroke-width:1.4}circle.n-red{fill:var(--card);stroke:var(--red);stroke-width:2}
circle.n-now{fill:var(--now)}circle.n-ghost{fill:var(--ghost)}text.n-num{font-size:10px;text-anchor:middle;fill:var(--fg);font-weight:600}
text.n-numnow{font-size:10px;text-anchor:middle;fill:var(--card);font-weight:700}text.n-lab{font-size:10.5px;fill:var(--muted)}
line.arrow{stroke:var(--now);stroke-width:1.6}path.arrowhead{fill:var(--now)}
@media (max-width:600px){h1{font-size:22px}}
"""


def write(res, model, plan, path):
    S = res["summary"]
    rods = {r["rod"]: r for r in res["rods"]}
    parts_html = []
    a = parts_html.append
    a('<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">')
    a("<title>V2 rod build order</title><style>" + CSS + "</style></head><body><main>")
    a("<h1>Overseer V2: rod build order</h1>")
    a(f'<p class="muted">Every carbon rod and tube on the frame, checked for a real way in: {_esc(res["frame"])}. '
      f"One straight move per part, each rod glued into the part that comes first and the next part slid onto it. "
      f"Allowances E (assumptions at the end), sockets C and M, access M.</p>")
    a('<div class="kpis">')
    for k, v in (("rods", S["rods"]), ("go in clean", S["clean"]), ("go in with a bend", S["bend"]), ("can't go in", S["problems"]),
                 ("glue-ups (epoxy mixes)", S["glueups"]), ("waits to set", S["set_waits"])):
        cls = ' class="bad"' if k == "can't go in" and v else ""
        a(f'<div class="kpi"><b{cls}>{v}</b>{_esc(k)}</div>')
    a("</div>")
    a('<div class="card">' + svg_frame(res, model, title="the frame by rod status") + "</div>")
    a('<div class="legend"><span><i style="border-color:var(--ok)"></i>goes in clean</span><span><i style="border-color:var(--bend)"></i>goes in with a '
      'small bend</span><span><i style="border-color:var(--bad)"></i>can\'t go in (problem)</span><span><i style="border-color:var(--ok);'
      'border-top-style:dashed"></i>core / battery area, being redesigned</span><span>circle number = the part\'s step</span></div>')

    # problems
    a("<h2>Problem rods</h2>")
    if not res["problems"]:
        a("<p>None: every rod seats in this order.</p>")
    else:
        a('<div class="tbl"><table><tr><th>Rod</th><th>Why it can\'t go in</th><th>Fix (owner)</th></tr>')
        for pr in res["problems"]:
            fx = "<br>".join(f'{_esc(f["fix"])} <span class="muted">({_esc(f["owner"])})</span>' for f in pr["fixes"][:3])
            red = ' <span class="tag">being redesigned</span>' if pr["redesign"] else ""
            a(f'<tr><td class="bad">{_esc(pr["rod"])}{red}<br><span class="muted">{_esc(pr["section"])}</span></td>'
              f'<td>{_esc(pr["why"])}</td><td>{fx}</td></tr>')
        a("</table></div>")

    # glue-ups
    a("<h2>The order, one glue-up at a time</h2>")
    a('<p class="muted">Each panel: what is already in and cured (light), this glue-up\'s parts with their step numbers and the direction '
      "each slides on (blue arrow), the rods it seats (blue, orange where they bend), problem rods red.</p>")
    a('<div class="grid">')
    seq = res["order"]
    for g in res["glueups"]:
        if g["kind"] == "bench":
            a('<div class="card"><h3>Glue-up ' + str(g["glueup"]) + f' <span class="muted">on the bench, {g["joints"]} joints</span></h3>'
              "<p>Glue each rod into its part first and let it cure: the part later slides in with the rod and the rod bends to "
              "reach its other socket.</p><p>" + "".join(f'<span class="tag">{_esc(b["rod"])} into {_esc(_short(b["into"]))}</span>'
                                                         for b in g["bench"]) + "</p></div>")
            continue
        before = set(seq[: g["steps"][0] - 1])
        focus = set(g["parts"])
        moves = {res["steps"][k - 1]["part"]: res["steps"][k - 1]["move"] for k in g["steps"]}
        a('<div class="card"><h3>Glue-up ' + str(g["glueup"]) + f' <span class="muted">steps {g["steps"][0]} to {g["steps"][-1]}, '
          f'{g["joints"]} joints</span></h3>'
          + (f'<p class="bad">Wait first: {_esc(g["why"])}.</p>' if g["wait_to_set_first"] else ""))
        a(svg_frame(res, model, w=420, h=280, focus=focus, before=before, moves=moves, title=f"glue-up {g['glueup']}"))
        a("</div>")
    a("</div>")

    # steps table
    a("<h2>Steps</h2><div class=\"tbl\"><table><tr><th>#</th><th>Glue-up</th><th>Part</th><th>Slides on</th><th>Rods it seats</th>"
      "<th>Access</th></tr>")
    for s in res["steps"]:
        seats = ", ".join(_esc(x) + ("*" if x in s["bends"] else "") for x in s["seats"]) or "-"
        fails = "".join(f' <span class="bad">{_esc(x)}</span>' for x in s["fails"])
        acc = []
        if s["sweep"] and not s["sweep"]["clear"]:
            acc.append(f'path hits {", ".join(s["sweep"]["blocked_by"])} at {s["sweep"]["blocked_at_mm"]} mm')
        if s["push"] and not s["push"]["clear"]:
            acc.append("no finger room behind it")
        elif s["push"] and s["push"]["tilt_deg"]:
            acc.append(f'push {s["push"]["tilt_deg"]:.0f} deg off its line')
        if s["rod_paths_blocked"]:
            acc.append("rod paths: " + ", ".join(s["rod_paths_blocked"]))
        if s["swab_blocked"]:
            acc.append("no swab room: " + ", ".join(s["swab_blocked"]))
        a(f'<tr><td>{s["step"]}</td><td>{s["glueup"]}</td><td>{_esc(_short(s["part"]))}</td><td>{_esc(s["move_words"])}</td>'
          f'<td>{seats}{fails}</td><td>{_esc("; ".join(acc)) or "clear"}</td></tr>')
    a("</table></div><p class=\"muted\">* seated with a small bend (needs its other joint cured first). Red: cannot seat in this "
      "move (a problem rod).</p>")

    # electronics
    a("<h2>Electronics: where each goes in</h2>")
    a(f'<p class="muted">Frame steps 1 to {len(seq)}, bumper domes at step {res["domes_step"]}, then the assembly\'s electronics stages in '
      f'their order. Every screw is probed with screws.py on this order (head room and a driver path, M); one that fails is tried at every '
      f'earlier stage to find the latest it passes. {_esc(S["screws"])} screws pass at their own stage.</p>')
    a('<div class="tbl"><table><tr><th>Stage</th><th>Goes in</th><th>Screws</th></tr>')
    for e in res["electronics"]:
        notes = []
        for x in e["screws_early"]:
            notes.append(f'{_esc(x["name"])}: {_esc(x["goes_in"])}')
        for x in e["screws_no_tool_path"]:
            notes.append(f'<span class="bad">{_esc(x)}: no tool path at any stage</span>')
        for x in e["screws_blocked_by_own_item"]:
            notes.append(f'<span class="bad">{_esc(x)}: head meets its own item\'s model</span>')
        for c in e.get("then_fail", []):
            notes.append(f'<span class="bad">{_esc(c["name"])} loses its path ({_esc(", ".join(c["blocked_by"]))})</span>')
        for x in e["slides"]:
            notes.append(f'{_esc(x["name"])}: {_esc(x["result"])}')
        cls = ' class="bad"' if e.get("deadlock") or e["screws_no_tool_path"] else ""
        a(f'<tr><td>{e["stage"]}. {_esc(e["what"])}</td><td{cls}>{_esc(e["goes_in"])}</td><td>{_esc(e["screws"])}'
          + ("<br>" + "<br>".join(notes) if notes else "") + "</td></tr>")
    a("</table></div>")
    if res.get("pending"):
        a("<h2>Pending</h2><ul>" + "".join(f"<li>{_esc(x)}</li>" for x in res["pending"]) + "</ul>")

    a("<h2>Assumptions (E)</h2><ul>")
    A = res["assumptions"]
    a(f'<li>Bend while assembling up to {A["sigma_frac"]:.0%} of the frame\'s carbon strength (3 x 1.5: 1000 MPa, 6 x 4: 600 MPa), '
      f'and no more than {A["hand_N"]:g} N of hand force on the rod.</li>')
    a(f'<li>Play: {A["clear_frac"]:.0%} of the nominal radial clearance (3.2 on 3.0, 6.2 on 6.0), the rod tilting in both bores.</li>')
    a(f'<li>Lead-in {A["chamfer"]} mm (C). J-B Weld Original: {A["pot_min"]:g} min working, {A["joint_min"]:g} min a joint, so at most '
      f'{S["joints_per_glueup_cap"]} joints a glue-up; sets 4 to 6 h before the next.</li>')
    a("<li>A move that bends a rod needs that rod's first joint cured, so the glue-ups break there (a rod that rides in with its part "
      "is glued into it on the bench first).</li></ul>")
    a("</main></body></html>")
    open(path, "w").write("".join(parts_html))
    return path
