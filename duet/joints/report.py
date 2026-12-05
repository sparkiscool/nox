"""The joint study's report (duet/joints/STUDY.md): the field table per drone (every candidate: grams, worst landing on the
stage A cases, its case and joint, the QS screen), the full --model v2 runs of the finalists, the pictures (the field and each
pick drawn on its frame) and duet/joints/results.json (what the page card and STUDY.md read).

    python3 -m duet.joints.report            # reads duet/joints/results_<drone>.json and duet/joints/full/*.json
"""
import os, sys, json, glob, math
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT)
from duet.joints import frames as JF            # noqa: E402
from duet.joints.field import GEOM, PROBES      # noqa: E402
from duet.joints.picks import CANDIDATES, PICK_SPECS, FINAL, CARD   # noqa: E402

PICS = os.path.join(HERE, "pics")


def stage_rows(drone, stage="A"):
    p = os.path.join(HERE, f"results_{drone}.json")
    J = json.load(open(p)).get(stage, {}) if os.path.exists(p) else {}
    rows = []
    for c in CANDIDATES[drone]:
        g = J.get(c["geom"])
        if not g:
            continue
        pr = g["probes"].get(c["probe"]) or {}
        qs = g.get("qs", {}).get(c["probe"]) or {}
        if pr.get("worst") is None:
            continue
        rows.append(dict(c, dm=pr.get("dm_total", g["dm_g"]), worst=pr["worst"], flag=pr.get("flag", ""), case=pr.get("case"),
                         check=pr.get("check"), where=pr.get("where"), qs=qs.get("worst"), qs_where=qs.get("where"),
                         qs_check=qs.get("check"), cg=g["cg"], low=pr.get("low", [])[:3]))
    return rows


def full_rows(drone):
    out = {}
    for f in sorted(glob.glob(os.path.join(HERE, "full", f"{drone}__*.json"))):
        r = json.load(open(f))
        if "probe" not in r:              # the T4 and fit records sit beside the full runs
            continue
        key = (r["geom"], r["probe"], json.dumps(r.get("caps_over"), sort_keys=True) if r.get("caps_over") else "")
        out[key] = r
    return out


def pareto(rows):
    pts = sorted(rows, key=lambda r: (r["dm"], -r["worst"]))
    front, best = [], -1
    for r in pts:
        if r["worst"] > best + 1e-6:
            front.append(r); best = r["worst"]
    return front


def fig_field(drone, rows, base, picks, finals=()):
    """every candidate's stage A height against its grams (dots), the finalists' full runs (stars), today and the target"""
    from duet.joints import pilplot as PP
    os.makedirs(PICS, exist_ok=True)
    W, H = 1100, 660
    im, dr = PP.canvas(W, H)
    kinds = {"socket": "#1f77b4", "print": "#9467bd", "member": "#2ca02c", "layout": "#ff7f0e", "combo": "#d62728", "base": "#000000"}
    xs = [r["dm"] for r in rows] + [f["dm_g"] for f in finals]
    ys = [r["worst"] for r in rows] + [f["worst_cm"] for f in finals] + [30.0]
    ax = PP.Axes(dr, (90, 50, W - 30, H - 70), (min(xs) - 0.6, max(xs) + 0.8), (0.0, max(ys) * 1.08))
    ax.frame(f"{drone.capitalize()} V2: the joint field ({len(rows)} candidates), --model v2",
             "mass change, g (E)", "worst landing, cm (F: dots stage A, stars full runs)")
    ax.hline(base, "#888888", 1, dash=5)
    ax.text(ax.xlim[1], base, f"today, stage A {base:.1f}", "#666666", 9, dx=-6, dy=-5, anchor="rs")
    ax.hline(30.0, "#2ca02c", 2, dash=4)
    ax.text(ax.xlim[1], 30.0, "target 30 cm (2.43 m/s, DEFAULT)", "#2ca02c", 9, dx=-6, dy=-5, anchor="rs")
    fr = pareto(rows)
    ax.line([r["dm"] for r in fr], [r["worst"] for r in fr], "#e8a0a0", 2)
    for r in rows:
        ax.marker(r["dm"], r["worst"], kinds.get(r["kind"], "#7f7f7f"), 6, "^" if r["flag"] == ">" else "o")
    for r in rows:
        if r["label"] in picks:
            ax.text(r["dm"], r["worst"], f"{r['label']} (stage A)", "#333333", 9, dx=8, dy=-6)
    # the finalists' labels in a column right of the stars, stacked so none overlaps, each on a leader line
    lab = []
    for f in finals:
        tag = " (pick)" if f.get("top") == 1 else " (runner-up)" if f.get("top") == 2 else ""
        ax.marker(f["dm_g"], f["worst_cm"], "#111111", 11, "*")
        lab.append((ax.px(f["dm_g"], f["worst_cm"]), f"{f['label']}{tag}: {f['worst_cm']:.1f} cm", f.get("top")))
    lab.sort(key=lambda t: t[0][1])
    col = max(u for (u, _), _, _ in lab) + 70 if lab else 0
    ys, last = [], -1e9
    for (u, v), _, _ in lab:
        last = max(v, last + 15); ys.append(last)
    for ((u, v), s, top), y in zip(lab, ys):
        dr.line([(u + 8, v), (col - 4, y)], fill=(150, 150, 150), width=1)
        dr.text((col, y), s, fill=(17, 17, 17) if not top else (200, 30, 30), font=PP.font(10), anchor="lm")
    names = {"socket": "socket depth / wall / sleeve", "print": "node print direction", "member": "member added or changed",
             "layout": "layout (node moved, mass moved)", "combo": "combination", "base": "today"}
    PP.legend(dr, W - 300, H - 70 - 8 * 18 - 14,
              [(names[k], c, "o") for k, c in kinds.items()] + [("above the ladder (extrapolated)", "#555555", "^"),
                                                                ("finalist, full run with the 30 deg faces", "#111111", "*")])
    out = os.path.join(PICS, f"field_{drone}.png")
    im.save(out)
    return os.path.relpath(out, ROOT)


def fig_pick(drone, name, spec):
    """the pick drawn on its frame: top and side views, today's members grey, the changed ones in colour, labelled"""
    from duet.joints import pilplot as PP
    os.makedirs(PICS, exist_ok=True)
    fr0, _ = JF.FRAMES[drone]
    F0 = json.load(open(os.path.join(ROOT, fr0)))
    F, dm, notes = JF.apply(drone, F0, spec["edits"], print_dirs={})
    X = np.array(F["nodes"]); nn = F["node_names"]
    changed = set(spec.get("highlight", []))
    for e in spec["edits"]:
        if e[0] in ("section", "sock"):
            changed.add(e[1])
        elif e[0] == "member":
            changed.add(e[7] if len(e) > 7 else f"{e[1]}-{e[2]}")
        elif e[0] == "through":
            changed.update([e[2], e[3]])
    nodes_mark = set(spec.get("nodes", []))
    for e in spec["edits"]:
        if e[0] in ("node", "print_dir", "move"):
            nodes_mark.update([e[1]] if isinstance(e[1], str) else e[1])
    nodes_mark = {n for n in nodes_mark if not (n[:1] in "XU" and n[1:] in nodes_mark)}    # a foot moved with its node
    W, H = 1320, 600
    im, dr = PP.canvas(W, H)
    title = f"{drone.capitalize()} {spec.get('role', 'pick')} ({name}): {spec['title']} ({dm + spec.get('dm_extra', 0.0):+.1f} g, E)"
    dr.text((W / 2, 14), title, fill=PP.DARK, font=PP.font(14), anchor="mt")
    z = spec.get("zoom")
    for box, (a, b), ttl in (((70, 70, 600, H - 50), (0, 1), "top (x forward, y left), mm"),
                             ((700, 70, W - 30, H - 50), (0, 2), "side (x forward, z up), mm")):
        lim_a = z[0] if z else (X[:, a].min() - 10, X[:, a].max() + 10)
        lim_b = (z[1] if b == 1 else z[2]) if z else (X[:, b].min() - 10, X[:, b].max() + 10)
        ax = PP.Axes(dr, box, lim_a, lim_b, equal=True)
        ax.frame(ttl)
        hits = []
        for m in F["members"]:
            p, q = X[m["i"]], X[m["j"]]
            if m.get("name") in changed:
                hits.append((m, p, q))
            else:
                ax.line([p[a], q[a]], [p[b], q[b]], PP.GREY, 1)
        for bd in F.get("rigid_bodies") or []:
            c = bd["cg"]
            ax.marker(c[a], c[b], "#444444", 4, "x")
            ax.text(c[a], c[b], bd["name"], "#444444", 9, dx=5, dy=12)
        for k, (m, p, q) in enumerate(hits):
            ax.line([p[a], q[a]], [p[b], q[b]], "#d62728", 4)
            mid = (0.35 + 0.3 * (k % 3) / 2) * p + (0.65 - 0.3 * (k % 3) / 2) * q
            ax.text(mid[a], mid[b], m["name"], "#d62728", 10, dx=4, dy=-6 if k % 2 == 0 else 16)
        for nm in nodes_mark:
            if nm in nn:
                x = X[nn.index(nm)]
                ax.marker(x[a], x[b], "#1f77b4", 7, "o", fill=False)
                ax.text(x[a], x[b], nm, "#1f77b4", 11, dx=-18, dy=18)
    out = os.path.join(PICS, f"pick_{drone}_{name}.png")
    im.save(out)
    return os.path.relpath(out, ROOT)


def final_rows(drone):
    """the finalists: the full --model v2 run with the 30 deg faces (t30), the sources' bracket and the carbon check off the
    stage A ladder of the matching candidate, T4 (crash) and the fit / field check"""
    J = json.load(open(os.path.join(HERE, f"results_{drone}.json"))).get("A", {})
    base_cg = None
    out = []
    for f in FINAL[drone]:
        p = os.path.join(HERE, "full", f"{drone}__{f['geom']}__{f['probe']}__t30.json")
        if not os.path.exists(p):
            continue
        r = json.load(open(p))
        lg, lp = f["ladder"]
        pr = (J.get(lg) or {}).get("probes", {})
        get = lambda k: (pr.get(k) or {}).get("worst")              # noqa: E731
        t4p = os.path.join(HERE, "full", f"{drone}__{f['geom']}__t4.json")
        t4 = json.load(open(t4p)) if os.path.exists(t4p) else None
        ftp = os.path.join(HERE, "full", f"{drone}__{f['geom']}__fit.json")
        ft = json.load(open(ftp)) if os.path.exists(ftp) else None
        if base_cg is None:
            base_cg = np.array(r["cg"])
        tilt20 = [c for c in r["cases"] if "tilt30" not in c["case"]]
        w20 = min(tilt20, key=lambda c: c["h_cm"]) if tilt20 else None
        where = r["worst_where"]
        if r["worst_check"] == "spring capacity":       # a spring's own note is long: its name only
            where = where.split(":")[0].replace("velcro pack", "the pack's hook-and-loop mount (450 N, E)")
        row = dict(name=f["name"], label=f["label"], geom=f["geom"], dm_g=r["dm_g"], mass_g=r["mass_g"], worst_cm=r["worst_cm"],
                   worst_mps=r["worst_mps"], case=r["worst_case"].split(" on ")[0], check=r["worst_check"], where=where,
                   clears_30=bool(r["worst_cm"] >= 30.0), v2_cases_cm=w20["h_cm"] if w20 else None,
                   low=get(f"{lp}@low"), high=get(f"{lp}@high"), ladder=get(lp), rods=get(f"{lp}_rods"),
                   rods_where=((pr.get(f"{lp}_rods") or {}).get("check"), (pr.get(f"{lp}_rods") or {}).get("where")),
                   cg_shift_mm=round(float(np.linalg.norm(np.array(r["cg"]) - base_cg)), 2), cg=r["cg"],
                   crash=(f"{'pass' if t4['pass_1p5'] else 'FAIL'} {t4['v_min_mps']:.2f} m/s" if t4 else None),
                   crash_where=((t4.get("failure") or {}).get("check"), (t4.get("failure") or {}).get("where")) if t4 else None,
                   fit=ft, what=f.get("what"), top=f.get("top"))
        out.append(row)
    return out


def main():
    res = {}
    for drone in ("overseer", "scout"):
        rows = stage_rows(drone)
        if not rows:
            continue
        base = next((r["worst"] for r in rows if r["kind"] == "base"), None)
        for r in rows:
            r["gain"] = round(r["worst"] - base, 1) if base else None
            r["cm_per_g"] = round(r["gain"] / r["dm"], 2) if base and r["dm"] > 0.05 else None
        fulls = full_rows(drone)
        finals = final_rows(drone)
        lad = {tuple(f["ladder"]) for f in FINAL[drone] if f.get("top")}
        picks = [c["label"] for c in CANDIDATES[drone] if (c["geom"], c["probe"]) in lad]
        res[drone] = dict(base_stageA=base, rows=rows, pareto=[r["label"] for r in pareto(rows)],
                          full=[dict(geom=k[0], probe=k[1], caps=k[2], worst_cm=v["worst_cm"], case=v["worst_case"],
                                     check=v["worst_check"], where=v["worst_where"], dm_g=v["dm_g"], mass_g=v["mass_g"],
                                     qs_cm=v["qs_worst_cm"], qs_case=v["qs_case"]) for k, v in fulls.items()],
                          fig=fig_field(drone, rows, base, picks, finals))
        res[drone]["pick_figs"] = {n: fig_pick(drone, n, s) for n, s in PICK_SPECS.get(drone, {}).items()}
        res[drone]["final"] = finals
        print(drone, len(rows), "candidates; base", base, "; full runs", len(fulls))
        for r in sorted(rows, key=lambda r: -r["worst"]):
            print(f"  {r['label']:26s} {r['dm']:+6.2f} g  {r['worst']:6.1f}{r['flag']:1s} cm  {str(r['case'])[:22]:22s} "
                  f"{r['check']} {r['where']}  QS {r['qs']}")
    res["card_text"] = CARD["text"]
    for drone, lines in CARD["lines"].items():
        if drone in res:
            res[drone]["card_lines"] = lines
    json.dump(res, open(os.path.join(HERE, "results.json"), "w"), indent=1, default=float)


if __name__ == "__main__":
    main()
