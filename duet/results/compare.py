"""Duet comparison: per drone, every headline metric of the current design against the Duet one.

    python3 -m duet.results.compare        (or python3 duet/results/compare.py)

Reads duet/results/<design>.json (run_struct.py: T1 to T5) and <design>.mesh.json (run_mesh.py: T6 to T8) when they exist.
Writes duet/results/compare.json and duet/viewer/metrics.json (the page's table). Same code, same inputs, both designs.
"""
import json, os

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
PAIRS = {"scout": ("scout_v5", "scout_duet"), "overseer": ("overseer", "overseer_duet")}

# headline key -> (label, group, note); keys not listed keep their own name
LABELS = {
    "T1 mass_g": ("All-up mass", "Mass and balance", "pack in, every part and fastener in the manifest"),
    "T1 cg_offset_mm": ("CG off the thrust axis, pack in", "Mass and balance", "rule: 3 mm"),
    "T1 cg_offset_no_swap_mm": ("CG off the thrust axis, pack out", "Mass and balance", "rule: 3 mm"),
    "T2 thrust_to_weight": ("Thrust to weight", "Propulsion", "maker table, 3000 KV assumed for both (KV unconfirmed)"),
    "T2 hover_throttle": ("Hover throttle", "Propulsion", ""),
    "T2 hover_power_W": ("Hover power", "Propulsion", ""),
    "T2 hover_current_A": ("Hover current", "Propulsion", ""),
    "T2 hover_time_min": ("Hover time (80 % of the pack)", "Propulsion", ""),
    "T3 worst_util": ("Worst load ratio, 35 g crashes and 6 g landings", "Crash (static)", "1.0 = something breaks"),
    "T3 euler": ("Rod buckling ratio", "Crash (static)", "1.0 = a rod buckles"),
    "T3 socket_pullout": ("Socket pull-out ratio", "Crash (static)", "1.0 = a glued rod pulls out"),
    "T3 socket_side": ("Socket side-bearing ratio", "Crash (static)", ""),
    "T3 socket_moment": ("Socket bending ratio", "Crash (static)", ""),
    "T3 stress": ("Rod / tube stress ratio", "Crash (static)", ""),
    "T3 clearance": ("Prop clearance used in a crash", "Crash (static)", "share of the cage-to-prop gap the cage moves through"),
    "T3 worst_util_crash_and_flat": ("Worst load ratio, 14 crash directions and the flat landing", "Crash (static)", "the case set both repo models run"),
    "T3 deformation_max_mm": ("Cage deformation in a crash", "Crash (static)", "largest frame strain motion, the drone's own rigid motion taken out"),
    "T4 v_survive_min_mps": ("Survivable impact speed, worst direction", "Crash (impact energy)", "rigid wall, first part to fail"),
    "T4 v_survive_mean_mps": ("Survivable impact speed, mean of 14 directions", "Crash (impact energy)", ""),
    "T4 corner_v_survive_min_mps": ("Survivable speed, single-node corner hit", "Crash (impact energy)", ""),
    "T4 decel_g_max_at_3mps": ("Peak deceleration at 3 m/s", "Crash (impact energy)", "what the electronics feel"),
    "T4 peak_node_force_N_at_3mps": ("Peak contact force at 3 m/s", "Crash (impact energy)", ""),
    "T5 first_elastic_hz": ("First frame mode", "Stiffness and vibration", "higher keeps it out of the rotor bands"),
    "T5 pod_first_mode_min_hz": ("Motor mount first mode", "Stiffness and vibration", ""),
    "T5 sensor_first_mode_min_hz": ("Camera / sensor mount first mode", "Stiffness and vibration", "rule: 100 Hz"),
    "T5 modes_in_rotor_bands": ("Frame modes inside the rotor bands", "Stiffness and vibration", "1P and blade pass, hover to full"),
    "T5 modes_in_1P_band": ("Frame modes the 1P band sweeps through", "Stiffness and vibration", "hover to full throttle, 15 % margin"),
    "T5 pod_thrust_defl_max_mm_per_N": ("Motor mount flex under thrust", "Stiffness and vibration", "mm per N of thrust"),
    "M cage_first_margin_mm": ("Cage ahead of the electronics and camera", "Protection (meshes)", "least margin over 2000 directions; rule: 3 mm"),
    "M probe_margin_mm": ("Crash probes: cage ahead of every protected part", "Protection (meshes)", "edge and post probes; negative = a part is hit first"),
    "M probe_failures": ("Crash probe hits on a protected part", "Protection (meshes)", ""),
    "M shell_closed": ("Cage shell closed", "Protection (meshes)", ""),
    "M shell_largest_cell_mm": ("Largest cage opening", "Protection (meshes)", "inscribed circle between rod surfaces"),
    "M sphere_probe_r_mm": ("Largest ball (radius) that can reach anything inside", "Protection (meshes)", "capped at 120 mm"),
    "M sphere_probe_body_r_mm": ("Largest ball (radius) that can reach the body", "Protection (meshes)", ""),
    "M sphere_probe_motors_r_mm": ("Largest ball (radius) that can reach a motor", "Protection (meshes)", ""),
    "M sphere_probe_props_r_mm": ("Largest ball (radius) that can reach a prop", "Protection (meshes)", "a branch or a hand"),
    "M prop_clearance_body_mm": ("Body to prop keep-out, least gap", "Protection (meshes)", "repo rule: 12 mm"),
    "M prop_clearance_cage_mm": ("Cage to prop keep-out, least gap", "Protection (meshes)", ""),
    "M t6_gates_pass": ("Repo system check gates", "Protection (meshes)", "cage first, probes, shell, balance"),
    "M hull_L": ("Hull volume", "Size", "convex hull"),
    "M downwash_loss_pct": ("Downwash blocked by the frame", "Propulsion", "share of hover thrust lost on parts under the props"),
    "M print_mass_g": ("Printed mass (solid meshes)", "Printing", ""),
    "M print_time_h": ("Print time, every part", "Printing", "estimate"),
    "M overhang_45_mm2": ("Overhang area past 45 deg", "Printing", ""),
    "M support_volume_cm3": ("Support volume", "Printing", "estimate"),
    "M printed_parts": ("Printed parts", "Printing", ""),
    "M distinct_printed_files": ("Distinct print files", "Printing", ""),
    "M all_fit_bed": ("Every part fits the A1 mini bed", "Printing", "180 x 180 x 180"),
    "M solid_check_fails": ("Repo solid check fails", "Printing", "the hard gate"),
    "M carbon_cuts": ("Carbon pieces to cut", "Build", ""),
    "M carbon_length_m": ("Carbon length", "Build", ""),
}
SKIP = {"T3 spring",      # a spring utilisation (v5 has no spring: not a like-for-like metric)
        "T3 deflection_max_mm",  # total node motion: the Duet hull moves on its TPU caps by design; frame strain is compared instead
        "M mass_g_system_check", "M cg_off_thrust_axis_mm",   # the same numbers as T1, from the repo check
        "M distinct_prints", "M all_parts"}                    # counts with no better direction


def load(name, kind=""):
    p = os.path.join(HERE, f"{name}{kind}.json")
    return json.load(open(p)) if os.path.exists(p) else None


def rows_for(cur, duet):
    hc = dict((cur or {}).get("headline", {}))
    hd = dict((duet or {}).get("headline", {}))
    for src, dst in ((load_mesh(cur), hc), (load_mesh(duet), hd)):
        pass
    out = []
    keys = list(hc) + [k for k in hd if k not in hc]
    for k in keys:
        if k in SKIP or k.startswith("T4 body_decel"):
            continue
        a, b = hc.get(k, {}), hd.get(k, {})
        va, vb = a.get("value"), b.get("value")
        better = a.get("better") or b.get("better")
        lab, grp, note = LABELS.get(k, (k.split(" ", 1)[-1].replace("_", " "), "Other", ""))
        tag = b.get("tag") or a.get("tag") or "E"
        win = None
        if isinstance(va, (int, float)) and isinstance(vb, (int, float)) and better in ("lower", "higher"):
            win = (vb < va) if better == "lower" else (vb > va)
            if vb == va:
                win = None
        out.append(dict(key=k, metric=lab, unit=a.get("unit") or b.get("unit") or "", current=va, duet=vb, better=better,
                        tag=tag, group=grp, note=note, duet_wins=win))
    return out


def load_mesh(r):
    return None


# Spark 3 Dec, sensors inside the cage: the Duet's sensors are checked by the protection probes everywhere but their own field cone
# (opening "min_mm"), while a current design's sensors are exempt ("field": true, they sit outside its cage). Rows that count the
# sensors are then not like for like: they stay open, and the page's "Inside the cage" view compares the sensors on one rule.
SENSOR_ROWS = ("M cage_first_margin_mm", "M probe_margin_mm", "M probe_failures", "M t6_gates_pass")
ASSY = dict(scout=("duet/baseline/scout_v5.assembly.json", "duet/scout/scout_duet.assembly.json"),
            overseer=("duet/baseline/overseer.assembly.json", "duet/overseer/overseer_duet.assembly.json"))


def rules_differ(drone):
    def gated(f, key):
        f = os.path.join(REPO, f)
        A = json.load(open(f)) if os.path.exists(f) else {}
        return [o for o in A.get("openings", []) if o.get(key)]
    a, d = ASSY.get(drone, ("", ""))
    return bool(gated(d, "min_mm")) and bool(gated(a, "field"))


def main():
    comp, page = {}, {}
    for drone, (cn, dn) in PAIRS.items():
        cur, duet = load(cn), load(dn)
        hc, hd = {}, {}
        for r, h in ((cur, hc), (duet, hd)):
            if r:
                h.update(r.get("headline", {}))
        for name, h in ((cn, hc), (dn, hd)):
            m = load(name, ".mesh")
            if m:
                h.update({("M " + k): v for k, v in (m.get("headline") or m.get("metrics") or {}).items()})
        rows = rows_for(dict(headline=hc) if hc else None, dict(headline=hd) if hd else None)
        if rules_differ(drone):
            for r in rows:
                if r["key"] in SENSOR_ROWS:
                    r["duet_wins"] = None
                    r["note"] = ("not like for like: the Duet's sensors sit inside its cage and are checked, yours are exempt "
                                 "(outside the cage); see Inside the cage")
        comp[drone] = dict(current=cn, duet=dn, rows=rows,
                           wins=sum(1 for r in rows if r["duet_wins"] is True), losses=sum(1 for r in rows if r["duet_wins"] is False),
                           ties_or_open=sum(1 for r in rows if r["duet_wins"] is None))
        page[drone] = [dict(metric=r["metric"], unit=r["unit"], current=r["current"], duet=r["duet"], better=r["better"],
                            tag=r["tag"], group=r["group"], note=r["note"]) for r in rows if r["duet"] is not None or r["current"] is not None]
    json.dump(comp, open(os.path.join(HERE, "compare.json"), "w"), indent=1)
    json.dump(page, open(os.path.join(REPO, "duet/viewer/metrics.json"), "w"), indent=1)
    for d, c in comp.items():
        print(d, "wins", c["wins"], "losses", c["losses"], "open", c["ties_or_open"])
        for r in c["rows"]:
            if r["duet_wins"] is not True:
                print("   ", "LOSS" if r["duet_wins"] is False else "open", r["metric"], r["current"], r["duet"])


if __name__ == "__main__":
    main()
