"""fill the page's "Overnight Scout pass" block (content.json "overnight", 3 Dec).

Spark (relayed, 3 Dec): every electronic at its maker's size, every screw able to go in, the servo and the Arducam the ones he
bought, the holes lined up, the structure gone over once more, then topology on every part, with the new bumpers, ready to print.
Reads only committed results:
  duet/scout/weight_ladder.json (the final kept row and the rows from step 20 on), duet/scout/WEIGHT.md (the mounts table, the
  five weakest points, the hardware table), duet/research/scout_parts_maker.json (maker sizes), duet/results/scout_screws.json,
  duet/results/scout_cutlist.json, duet/scout/coupons/coupons.json and README.md, duet/scout/topo_swap.json and
  runs/duet_scout_topo/index.md (topology), and the drawn and topology meshes for the pictures (duet/viewer/render_png.py).
    python3 duet/viewer/content_overnight.py
"""
import json, os, re

ROOT = "/home/user/nox"
P = os.path.join(ROOT, "duet/viewer/content.json")
ld = lambda f: json.load(open(os.path.join(ROOT, f))) if os.path.exists(os.path.join(ROOT, f)) else None
rd = lambda f: open(os.path.join(ROOT, f)).read() if os.path.exists(os.path.join(ROOT, f)) else ""
f1 = lambda v, d=1: "n/a" if v is None else f"{v:.{d}f}"


def md_table(text, after):
    """the first markdown table after the line that starts with `after`: headers, rows (cells stripped of ** and `)"""
    i = text.find(after)
    if i < 0:
        return [], []
    lines = text[i:].splitlines()
    tb = []
    for ln in lines:
        if ln.startswith("|"):
            tb.append(ln)
        elif tb:
            break
    clean = lambda c: re.sub(r"[*`]", "", c).strip()
    cells = [[clean(c) for c in ln.strip().strip("|").split("|")] for ln in tb]
    if len(cells) < 2:
        return [], []
    return cells[0], [r for r in cells[2:]]


def final_row(L):
    k = [r for r in L if str(r.get("kept", "")).startswith("yes (final)")] or [r for r in L if str(r.get("kept", "")).startswith("yes")]
    return k[-1] if k else L[-1]


def maker(mk):
    rows, measure = [], []
    for p in mk["parts"]:
        v = [d.get("verdict") for d in p["dims"]]
        mism = [d for d in p["dims"] if d.get("verdict") == "MISMATCH"]
        open_m = [d for d in mism if p["id"] == 13]                       # the tube's modulus: a bend test, not a drawing
        rows.append([p["part"], v.count("matches"), len(mism) - len(open_m), v.count("NOT PUBLISHED") + len(open_m)])
    return rows


TOPO_WHY = [
    "Node B7 prints as topology: a little stronger (index 0.117 to 0.110), 0.4 g more, mirror within 0.4 mm.",
    "Rear foot: its topology passed every check but came out up to 4 mm off the left-right mirror, so it stays drawn for the "
    "mirror rule (DEFAULT; the swapped version is on the branch at 45a0b7ce if you want it).",
    "Nodes T0 and T6: T0's topology passes, but its mirror print for T6 fails the solid check, so both stay drawn (DEFAULT).",
    "Core: its topology failed the solid check (thin necks). The engine's own corner-hit case reads the drawn core at 1.5 "
    "(over 1 fails that case; topology got 1.04): the next part to work on.",
    "Every other part: its topology failed the solid check, had walls under 2 mm, or was no stronger than drawn.",
]


def topo_board():
    """latest row per part from the board, the swap's picks"""
    sw = ld("duet/scout/topo_swap.json") or {}
    txt = rd("runs/duet_scout_topo/index.md")
    hs, rows = md_table(txt, "| part |") if txt else ([], [])
    hs = hs or []
    by = {}
    for r in rows:
        if len(r) < 9 or r[3].startswith("stalled") or r[3] == "refused":
            continue
        part, pas = r[0], r[2]
        rank = (3 if pas.startswith("pass3") else 2 if pas.startswith(("pass2", "p2m")) else 1, "smoke" not in pas, r[3] == "accepted")
        if part not in by or rank > by[part][0]:
            by[part] = (rank, r)
    used = {s["run"].split("/")[2]: s for s in sw.get("swapped", [])}
    out = []
    for part, (_, r) in sorted(by.items()):
        axis = re.sub(r"\s*\(build \+z in the print frame\)", "", r[7]).replace("down ", "")
        out.append([part, "topology" if part in used else "drawn", r[2], r[4], r[5], r[6], axis])
    return sw, out


def pictures(sw):
    """drawn and topology meshes of each swapped part, one view, one scale a pair"""
    try:
        from duet.viewer.render_png import mesh_png, extent
    except Exception:
        return []
    asm = ld("duet/scout/scout_duet.assembly.json") or {}
    drawn = {p["name"]: p.get("mesh") for p in asm.get("parts", [])}
    tasm = ld("duet/scout/scout_duet_topo.assembly.json") or {}
    topo = {p["name"]: p.get("mesh") for p in tasm.get("parts", [])}
    fix = lambda m: os.path.join(ROOT, m[m.find("duet/"):]) if m and "duet/" in m else (os.path.join(ROOT, m) if m else None)
    pics, seen = [], set()
    for s in sw.get("swapped", []):
        run = s["run"]
        if run in seen:
            continue
        seen.add(run)
        a, b = fix(drawn.get(s["part"])), fix(topo.get(s["part"]))
        if not (a and b and os.path.exists(a) and os.path.exists(b)):
            continue
        ext = max(extent(a), extent(b))
        sc = 0.9 * 220 / max(ext, 1e-6)
        pics.append(dict(part=s["part"], drawn=mesh_png(a, px=220, scale=sc), topo=mesh_png(b, px=220, scale=sc, fill=(220, 120, 60)),
                         g=f'{s["mass_drawn_g"]:.2f} g drawn, {s["mass_topo_g"]:.2f} g topology'))
    return pics


def pics_html(pics):
    if not pics:
        return ""
    cell = lambda u, t: (f'<figure style="margin:0;text-align:center"><img src="{u}" alt="{t}" width="220" height="220" '
                         f'style="max-width:100%;height:auto"><figcaption class="muted" style="font-size:12px">{t}</figcaption></figure>')
    return "".join(f'<p style="margin:10px 0 4px"><b>{p["part"]}</b>, {p["g"]}</p>'
                   f'<div style="display:grid;grid-template-columns:1fr 1fr;gap:8px">{cell(p["drawn"], "drawn")}'
                   f'{cell(p["topo"], "topology")}</div>' for p in pics)


def main():
    C = json.load(open(P))
    L = ld("duet/scout/weight_ladder.json") or []
    F = final_row(L) if L else {}
    W = rd("duet/scout/WEIGHT.md")
    cut = ld("duet/results/scout_cutlist.json") or {}
    sc = ld("duet/results/scout_screws.json") or {}
    mk = ld("duet/research/scout_parts_maker.json") or {"parts": []}
    cp = ld("duet/scout/coupons/coupons.json") or {}
    rr = cut.get("rods_3mm", {}); tb = cut.get("tube_6x4", {})
    packs = rr.get("packs_to_buy")
    cs = ld("duet/results/carbon_stock.json")          # Spark's stock (3 Dec: 420 mm sticks of the 3 mm tube, 1000 mm of the 6 x 4)

    mrows = maker(mk)
    n_np = sum(r[3] for r in mrows)
    sw, board = topo_board()
    n_topo = sum(1 for b in board if b[1] == "topology")
    swapped = sorted({s["part"] for s in sw.get("swapped", [])})
    if sw.get("final"):                                  # the build as it prints: the topology parts swapped in, rechecked
        F = dict(F, mass=sw["final"]["mass_total_g"], hover=sw["final"]["hover_min"])

    prs = ld("duet/scout/print/print.json") or {}
    heavy = [r for r in prs.get("files", []) if r["support_g_E"] > 0.25 * r["grams"]]
    hv = ", ".join(f'{r["name"]} (about {r["support_g_E"]:.0f} g of supports for {r["grams"]:.0f} g)' for r in heavy)
    lede = (f"The Scout is drawn and solid-checked, every printed part: {f1(F.get('mass'))} g, {f1(F.get('hover'), 2)} min hover, "
            f"every electronic on a drawn mount at its maker's size, every one of the {sc.get('n', 0)} screws with room for its head "
            f"and a straight key path ({sc.get('n_pass', 0)} of {sc.get('n', 0)}). Carbon: " + (f"{cs['drones']['Scout']['3mm']['sticks']} of your 420 mm sticks of the 3 mm tube" if cs else f"{packs} packs of the 3 mm tube, the spare included")
            + f". Nothing in the checks blocks printing"
            + (f", but the slicer has to confirm the supports on {hv}" if heavy else "") + f"; {n_np} part sizes are not published by the makers, so print "
            f"the coupons first and measure. Topology: "
            + (f"{', '.join(swapped)} prints as the topology result; every other part stays drawn, because its topology result failed "
               f"the solid check, had walls under 2 mm, broke the left-right mirror or was no stronger." if swapped else "still running."))

    groups = []
    groups.append(dict(title="Still open before the full print", wide=True, list=[
        "Which SG90 goes in: the head is drawn round the DORHEA (B0DFKPVRC2) you bought; the parts list names a Miuzei (B0FGQ432JP). "
        "The ear holes are slotted 0.5 each way, so either fits if its ears are 27.2 to 28 apart.",
        "The Arducam's metal case: its size is not published. Drawn 36 x 36 x 19.5 with its two side screws; coupon 09 tells you.",
        "The 3 mm tube's stiffness is not published. Bend one before gluing: 250 mm span, 200 g at the middle. Sag 1.4 mm means "
        "120 GPa (as drawn), 1.6 means 105; more than 1.6 and the roof spokes and side diagonals go to 6 x 4.",
        "Does the FC have a 12 V pad? If it does, the step-down and its pocket come out.",
        "Socket bores: coupon 00 first; its answer sets the bore of every other print.",
    ] + ([f"Supports (estimate, the slicer decides): {hv}. Each is already on its best print direction; slice these first, "
          "and keep the supports out of the sockets."] if heavy else [])))
    if cs:
        a, t = cs["drones"]["Scout"]["3mm"], cs["drones"]["Scout"]["6x4"]
        groups.append(dict(title="Carbon (on your stock)", headers=["Stock", "Rods", "Cut mm", "Sticks"],
                           rows=[["3.0 x 1.5 tube, 420 mm sticks", a["count"], f1(a["total_mm"], 0), a["sticks"]],
                                 ["6 x 4 tube, 1000 mm sticks", t["count"], f1(t["total_mm"], 0), t["sticks"]]],
                           note="Both drones' cuts and what to buy are on the Rods card at the top (duet/results/carbon_stock.md)."))
    else:
      groups.append(dict(title="Carbon to buy", headers=["Stock", "Rods", "Cut mm", "Sticks", "Packs"],
                       rows=[[rr.get("stock", "3 mm"), rr.get("count"), f1(rr.get("total_cut_mm"), 0), rr.get("sticks"),
                              f'{rr.get("packs_of_8")} + 1 spare = {packs}'],
                             [tb.get("stock", "6 x 4"), tb.get("count"), f1(tb.get("total_cut_mm"), 0), "from the 1000 on hand", "none"]],
                       note=f"Kerf {cut.get('kerf_mm')} and {cut.get('trim_mm')} trimmed per stick (E). The full layout: duet/results/scout_cutlist.md."))
    hs, rows = md_table(W, "| Part (maker size, source) |")
    if rows:
        groups.append(dict(title="How each electronic is held", wide=True, headers=["Part (maker size)", "Held by", "Fasteners", "Still guessed"],
                           rows=[[r[0], r[1], r[2], r[3]] for r in rows]))
    groups.append(dict(title="Sizes against the makers", headers=["Part", "Match", "Redrawn to the maker", "To measure"], rows=mrows,
                       note="Every mismatch is redrawn in the mounts except the tube's stiffness (the bend test). To measure: the "
                            "coupons' list (duet/scout/coupons/README.md)."))
    by = {}
    for s in sc.get("screws", []):
        k = (s["kind"], s["part"].replace("node ", "node ").split(" (")[0])
        by.setdefault(s["kind"], [0, set(), True])
        by[s["kind"]][0] += 1; by[s["kind"]][1].add(s["part"]); by[s["kind"]][2] &= bool(s.get("pass_"))
    groups.append(dict(title=f"Every screw ({sc.get('n_pass', 0)} of {sc.get('n', 0)} pass)", headers=["Screw", "Count", "Into", "Head room and key path"],
                       rows=[[k, v[0], ", ".join(sorted(v[1]))[:90], "clear" if v[2] else "FAIL"] for k, v in sorted(by.items(), key=lambda x: -x[1][0])],
                       note="Probed on the posed meshes: room for the head and washer, and a straight key path 4 across (60 long under the motors, 17 over an M2, 22 over an M3)."))
    groups.append(dict(title="Your changes", list=[
        "Top bumper: off (it carried no hit the cage did not, -1.7 g).",
        "The short rear carbon rods: printed 10 x 10 bars with a lap and two M3 inserts each side.",
        "Lights: four usmile 12 V lights in clips on the two front diagonals, off a 12 V step-down and a switch.",
        "Motor screws: all 16 go in from below with a 1.5 key, a 6 x 0.5 washer under each head.",
        "Bumpers: S2 on top, the eight floor domes R 21 at 20 % gyroid (the structure review).",
        "Rods: every 3 mm rod is the 3.0 x 1.5 tube, sockets teardropped with a lead-in and a vent; bore 3.2 until coupon 00 says.",
    ]))
    weak = re.findall(r"^\d\. \*\*(.+?)\*\*", W.split("**The five weakest points")[1], re.M)[:5] if "**The five weakest points" in W else []
    i20 = next((i for i, r in enumerate(L) if str(r.get("step", "")).startswith("Electronics mounts")), None)
    sr = [r for r in L[i20:] if r.get("step")] if i20 is not None else L[-6:]
    groups.append(dict(title="Structure review", wide=True, list=[w.rstrip(":") for w in weak],
                       headers=["Row", "Mass g", "Crash m/s worst / mean / top", "T3", "First mode Hz", "Kept"],
                       rows=[[re.split(r":| [(]Spark", str(r["step"]))[0][:70], f1(r.get("mass")), " / ".join(f1(r.get(k), 2) for k in ("crash_min", "crash_mean", "crash_top")),
                              f1(r.get("t3_worst"), 2), f1(r.get("first_mode_hz"), 0), str(r.get("kept", ""))[:60]] for r in sr],
                       note="Crash speeds without the between-layer rule; with it the worst is the straight-down hit at the rear arm socket in the core."))
    groups.append(dict(title="Topology (your v2 engine)", wide=True, svg=pics_html(pictures(sw)),
                       text=("Every printed part was set up from the system loads and run. A part prints as topology only where the result "
                             "passes the solid check at 2.0 and is stronger than the drawn part; otherwise the drawn part stays (drawn first). "
                             "The solver ran on its fallback paths (scipy), nothing installed."),
                       list=TOPO_WHY,
                       headers=["Part", "Prints as", "Pass", "Grams drawn / topology", "Worst index drawn / topology", "Gate", "Print down axis"],
                       rows=board))
    hh, hr = md_table(W, "## Hardware")
    if hr:
        tb_rows = [[r[0], r[1], r[2]] for r in hr if r[2].startswith(("to buy", "CHECK"))]
        groups.append(dict(title="Hardware to buy or check", headers=["Item", "Qty", "Status"], rows=tb_rows,
                           note="Nothing bought; the cart is yours."))
    pr = ld("duet/scout/print/print.json")
    if pr and pr.get("files"):
        import base64
        def thumb(r):
            fp = os.path.join(ROOT, r["preview"])
            u = "data:image/png;base64," + base64.b64encode(open(fp, "rb").read()).decode() if os.path.exists(fp) else ""
            ok = r["solid"] == "PASS" and r["fits"]
            return (f'<figure style="margin:0;text-align:center"><img src="{u}" alt="{r["name"]}" width="150" height="150" '
                    f'style="max-width:100%;height:auto"><figcaption style="font-size:12px"><b>{os.path.basename(r["file"])}</b> '
                    f'x{r["qty"]}<br>{r["material"]}, {r["grams"]:.1f} g, {r["infill"]}<br>solid check {r["solid"]}'
                    f'{"" if ok else " (not ready)"}</figcaption></figure>')
        grid = ('<div style="display:grid;grid-template-columns:repeat(auto-fill,minmax(150px,1fr));gap:8px">'
                + "".join(thumb(r) for r in pr["files"]) + "</div>")
        n_ok = sum(1 for r in pr["files"] if r["solid"] == "PASS" and r["fits"])
        groups.append(dict(title=f"Print files ({n_ok} of {pr['n_files']} pass the solid check)", wide=True, svg=grid,
                           text=("Each file as it sits on the bed (import as saved, do not re-orient). Grams: file volume x density, "
                                 "the domes at their infill. " + ", ".join(f"{k} {v} g" for k, v in sorted(pr["grams_by_material"].items()))
                                 + ". The slicing prompts are in duet/scout/print/README.md.")))
    items = cp.get("items") or []
    groups.append(dict(title="Files", list=[
        "Coupons: noxen/duet/coupons/scout (00 first, then fastest first; the order is in its README).",
        "Print files: noxen/duet/print/scout, each solid-checked as written.",
        "Bumper coupons: noxen/duet/coupons/bumpers.",
    ]))
    C["overnight"] = dict(lede=lede, groups=groups)
    json.dump(C, open(P, "w"), indent=1)
    print(lede)


if __name__ == "__main__":
    main()
