"""Duet mesh tests T6 (protection), T7 (downwash), T8 (printability) on one assembly manifest; writes every metric with its tag.

python3 duet/tests/run_mesh.py <assembly.json> [--frame <frame.json>] --out <results.json>
        [--overlay o.json] [--only t6,t7,t8] [--no-solid] [--no-probes] [--no-sphere] [--fit] [--mass-g g] [--jobs 2]

The manifest is the repo's system_check format with Duet's `props` list (duet/SPEC.md 1); mesh paths absolute or relative to the
manifest, this repo or Spark's read-only repo. A baseline manifest from Spark's repo (systems/scout_v5.assembly.json,
systems/overseer.assembly.json) picks up duet/tests/baselines/<stem>.overlay.json by itself (its props, and for the Scout v5
the protected set, openings, cg_ref and cage_shell its manifest does not declare); --overlay none turns that off.
`metrics` holds the headline numbers for duet/results/compare.json: {key: {value, tag, better: lower|higher|true, unit}}.
"""
import argparse, json, os, sys, time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mesh_common as mc  # noqa: E402


def auto_overlay(manifest):
    stem = os.path.basename(manifest).replace(".assembly.json", "")
    p = os.path.join(mc.HERE, "baselines", f"{stem}.overlay.json")
    return p if os.path.abspath(manifest).startswith(os.path.abspath(mc.RO_REPO)) and os.path.exists(p) else None


def m(value, tag, better, unit="", **kw):
    d = dict(value=value, tag=tag, better=better, unit=unit); d.update(kw); return d


def headline(res):
    out = {}
    t6 = res.get("t6")
    if t6:
        s = t6["t6"]
        cf = s["cage_first"]
        if "margin_mm" in cf:
            out["cage_first_margin_mm"] = m(cf["margin_mm"]["value"], cf["margin_mm"]["tag"], "higher", "mm", worst_part=cf["worst_part"], pass_=cf["pass_"])
        pr = s["probes"]
        if "margin_mm" in pr:
            out["probe_margin_mm"] = m(pr["margin_mm"]["value"], pr["margin_mm"]["tag"], "higher", "mm", probe=pr["worst"]["probe"], part=pr["worst"]["part"],
                                       unshielded=pr["worst"]["unshielded"], pass_=pr["pass_"])
            out["probe_failures"] = m(pr["n_fail"], pr["margin_mm"]["tag"], "lower", "probe x part rows")
        sh = s["shell"]
        if "closed" in sh:
            out["shell_closed"] = m(bool(sh["closed"]), "C", "true", "", gap_share=sh["gap_share"], mirror_ok=bool(sh["mirror"] and sh["mirror"]["node_err_mm"] <= 0.5 and sh["mirror"]["rods_unmatched"] == 0) if sh.get("mirror") else None)
            out["shell_largest_cell_mm"] = m(sh["largest_cell_mm"]["value"], "C", "lower", "mm (inscribed circle between rod surfaces)")
        b = s["balance"]
        if "cg_off_axis_mm" in b:
            out["cg_off_thrust_axis_mm"] = m(b["cg_off_axis_mm"]["value"], b["cg_off_axis_mm"]["tag"], "lower", "mm", pass_=b["pass_"])
        out["t6_gates_pass"] = m(bool(s["pass_gates"]), "M", "true", "cage first, probes, shell, balance (system_check)")
        sp = s.get("sphere_probe")
        if sp and sp.get("applies"):
            out["sphere_probe_r_mm"] = m(sp["r_mm"]["value"], "M", "lower", "mm", unbounded=sp["unbounded"], part=(sp["where"] or {}).get("part"))
            for cat, c in sp.get("per_category", {}).items():
                out[f"sphere_probe_{cat}_r_mm"] = m(c["r_mm"]["value"], "M", "lower", "mm", unbounded=c.get("unbounded"), part=(c.get("where") or {}).get("part"))
        out["mass_g_system_check"] = m(s["mass_g"]["value"], s["mass_g"]["tag"], "lower", "g")
        out["hull_L"] = m(s["hull_L"]["value"], s["hull_L"]["tag"], "lower", "L")
    t7 = res.get("t7")
    if t7 and t7.get("applies"):
        out["downwash_loss_pct"] = m(t7["loss_pct"]["value"], "E", "lower", "% of hover thrust")
    t8 = res.get("t8")
    if t8:
        out["print_mass_g"] = m(t8["print_mass_g"]["value"], "M", "lower", "g (solid mesh volume x density)")
        out["print_time_h"] = m(t8["print_time_h_E"]["value"], "E", "lower", "h")
        out["overhang_45_mm2"] = m(t8["overhang_45_mm2"]["value"], "M", "lower", "mm2")
        out["support_volume_cm3"] = m(t8["support_volume_cm3_E"]["value"], "E", "lower", "cm3")
        out["printed_parts"] = m(t8["printed_parts"]["value"], "C", "lower", "instances")
        out["distinct_printed_files"] = m(t8["distinct_files"]["value"], "M", "lower", "files")
        out["distinct_prints"] = m(t8["distinct_prints"]["value"], "M", "lower", "file x mirror")
        out["all_parts"] = m(t8["all_parts"]["value"], "C", "lower", "manifest parts")
        out["all_fit_bed"] = m(bool(t8["all_fit_bed"]), "M", "true", "180 x 180 x 180", not_fitting=t8["not_fitting"])
        out["solid_check_fails"] = m(len(t8["solid_check_fail"]), "M", "lower", "parts", parts=t8["solid_check_fail"], not_run=t8["solid_check_not_run"])
        cc = t8["carbon_cuts"]
        out["carbon_cuts"] = m(cc["count"], "M" if "mesh" in cc["source"] else "C", "lower", "pieces")
        out["carbon_length_m"] = m(cc["total_m"], "M" if "mesh" in cc["source"] else "C", "lower", "m")
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("manifest"); ap.add_argument("--frame"); ap.add_argument("--out", required=True); ap.add_argument("--overlay")
    ap.add_argument("--only", default="t6,t7,t8"); ap.add_argument("--no-solid", action="store_true"); ap.add_argument("--no-probes", action="store_true")
    ap.add_argument("--no-sphere", action="store_true"); ap.add_argument("--fit", action="store_true"); ap.add_argument("--mass-g", type=float)
    ap.add_argument("--jobs", type=int, default=2); ap.add_argument("--solid-max-gb", type=float, default=5.0)
    a = ap.parse_args(argv)
    mc.repo_tools()
    ov = None if a.overlay == "none" else (a.overlay or auto_overlay(a.manifest))
    only = set(a.only.split(","))
    t0 = time.time()
    res = dict(manifest=os.path.abspath(a.manifest), overlay=ov, frame=a.frame, started=time.strftime("%Y-%m-%d %H:%M:%S"),
               tags="P measured, M mesh, C CAD / manifest, E estimate (CLAUDE.md)")
    print(f"run_mesh: {a.manifest}" + (f" + overlay {os.path.basename(ov)}" if ov else ""))
    if "t6" in only:
        import protection
        res["t6"] = protection.run(a.manifest, ov, a.fit, False if a.no_probes else None, not a.no_sphere)
        import clearance
        res["clearance"] = clearance.run(a.manifest, ov)
    if "t7" in only:
        import downwash
        res["t7"] = downwash.run(a.manifest, ov, a.frame, a.mass_g)
    if "t8" in only:
        import printability
        res["t8"] = printability.run(a.manifest, ov, a.frame, not a.no_solid, a.jobs, a.solid_max_gb)
    res["metrics"] = headline(res)
    if res.get("clearance"):
        import clearance
        res["metrics"].update(clearance.metrics(res["clearance"]))
    res["seconds"] = round(time.time() - t0, 1)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    json.dump(mc.to_jsonable(res), open(a.out, "w"), indent=1)
    print(f"run_mesh: wrote {a.out} ({res['seconds']:.0f} s)")
    for k, v in res["metrics"].items():
        print(f"  {k}: {v['value']} {v.get('unit', '')} ({v['tag']})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
