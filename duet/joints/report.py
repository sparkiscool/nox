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
from duet.joints.picks import CANDIDATES, PICK_SPECS, FINAL   # noqa: E402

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


def fig_field(drone, rows, base, picks):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    os.makedirs(PICS, exist_ok=True)
    fig, ax = plt.subplots(figsize=(9.5, 5.6), dpi=110)
    kinds = {"socket": "#1f77b4", "print": "#9467bd", "member": "#2ca02c", "layout": "#ff7f0e", "combo": "#d62728", "base": "#000000"}
    for r in rows:
        ax.scatter(r["dm"], r["worst"], s=36, color=kinds.get(r["kind"], "#7f7f7f"), zorder=3, alpha=0.85,
                   marker="^" if r["flag"] == ">" else "o")
    fr = pareto(rows)
    ax.plot([r["dm"] for r in fr], [r["worst"] for r in fr], color="#d62728", lw=1.0, alpha=0.5, zorder=2)
    for r in rows:
        if r["label"] in picks or r is fr[-1] or r["kind"] == "base":
            ax.annotate(r["label"], (r["dm"], r["worst"]), xytext=(5, 4), textcoords="offset points", fontsize=8)
    ax.axhline(base, color="#888", lw=0.8, ls="--")
    for k, col in kinds.items():
        ax.scatter([], [], color=col, label={"socket": "socket depth / wall / sleeve", "print": "node print direction",
                                              "member": "member added or changed", "layout": "layout (node moved, mass moved)",
                                              "combo": "combination", "base": "today"}[k])
    ax.scatter([], [], marker="^", color="#555", label="above the ladder (extrapolated)")
    ax.legend(fontsize=8, loc="lower right")
    ax.set_xlabel("mass change, g (E)"); ax.set_ylabel("worst landing, cm (F, stage A cases, one mirror side)")
    ax.set_title(f"{drone.capitalize()} V2: the joint field ({len(rows)} candidates), --model v2")
    ax.grid(alpha=0.3)
    out = os.path.join(PICS, f"field_{drone}.png")
    fig.tight_layout(); fig.savefig(out); plt.close(fig)
    return os.path.relpath(out, ROOT)


def fig_pick(drone, name, spec):
    """the pick drawn on its frame: top and side views, today's members grey, the changed ones in colour, labelled"""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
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
    fig, axs = plt.subplots(1, 2, figsize=(12, 5.2), dpi=110, gridspec_kw=dict(width_ratios=[1, 1.25]))
    for ax, (a, b), ttl in ((axs[0], (0, 1), "top (x forward, y left)"), (axs[1], (0, 2), "side (x forward, z up)")):
        for m in F["members"]:
            p, q = X[m["i"]], X[m["j"]]
            hit = m.get("name") in changed
            ax.plot([p[a], q[a]], [p[b], q[b]], color="#d62728" if hit else "#bbbbbb", lw=2.6 if hit else 0.8,
                    zorder=3 if hit else 1)
            if hit:
                mid = 0.5 * (p + q)
                ax.annotate(m["name"], (mid[a], mid[b]), fontsize=7, color="#d62728", xytext=(3, 3), textcoords="offset points")
        for nm in nodes_mark:
            if nm in nn:
                x = X[nn.index(nm)]
                ax.scatter(x[a], x[b], s=60, facecolor="none", edgecolor="#1f77b4", lw=1.6, zorder=4)
                ax.annotate(nm, (x[a], x[b]), fontsize=8, color="#1f77b4", xytext=(-14, -12), textcoords="offset points")
        for bd in F.get("rigid_bodies") or []:
            c = bd["cg"]; ax.scatter(c[a], c[b], s=24, color="#444", marker="x", zorder=2)
            ax.annotate(bd["name"], (c[a], c[b]), fontsize=7, color="#444", xytext=(3, -9), textcoords="offset points")
        ax.set_aspect("equal"); ax.set_title(ttl, fontsize=9); ax.grid(alpha=0.25)
        if spec.get("zoom"):
            z = spec["zoom"]; ax.set_xlim(z[0]); ax.set_ylim(z[1] if b == 1 else z[2])
    fig.suptitle(f"{drone.capitalize()} pick {name}: {spec['title']} ({dm + spec.get('dm_extra', 0.0):+.1f} g, E)", fontsize=10)
    out = os.path.join(PICS, f"pick_{drone}_{name}.png")
    fig.tight_layout(); fig.savefig(out); plt.close(fig)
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
        row = dict(name=f["name"], label=f["label"], geom=f["geom"], dm_g=r["dm_g"], mass_g=r["mass_g"], worst_cm=r["worst_cm"],
                   worst_mps=r["worst_mps"], case=r["worst_case"].split(" on ")[0], check=r["worst_check"], where=r["worst_where"],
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
        picks = [p for p in PICK_SPECS.get(drone, {})]
        res[drone] = dict(base_stageA=base, rows=rows, pareto=[r["label"] for r in pareto(rows)],
                          full=[dict(geom=k[0], probe=k[1], caps=k[2], worst_cm=v["worst_cm"], case=v["worst_case"],
                                     check=v["worst_check"], where=v["worst_where"], dm_g=v["dm_g"], mass_g=v["mass_g"],
                                     qs_cm=v["qs_worst_cm"], qs_case=v["qs_case"]) for k, v in fulls.items()],
                          fig=fig_field(drone, rows, base, picks))
        res[drone]["pick_figs"] = {n: fig_pick(drone, n, s) for n, s in PICK_SPECS.get(drone, {}).items()}
        res[drone]["final"] = final_rows(drone)
        print(drone, len(rows), "candidates; base", base, "; full runs", len(fulls))
        for r in sorted(rows, key=lambda r: -r["worst"]):
            print(f"  {r['label']:26s} {r['dm']:+6.2f} g  {r['worst']:6.1f}{r['flag']:1s} cm  {str(r['case'])[:22]:22s} "
                  f"{r['check']} {r['where']}  QS {r['qs']}")
    json.dump(res, open(os.path.join(HERE, "results.json"), "w"), indent=1, default=float)


if __name__ == "__main__":
    main()
