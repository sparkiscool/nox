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
}
SKIP = {"T3 spring",      # a spring utilisation (v5 has no spring: not a like-for-like metric)
        "T3 deflection_max_mm"}  # total node motion: the Duet hull moves on its TPU caps by design; frame strain is compared instead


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
                h.update(m.get("headline", {}))
        rows = rows_for(dict(headline=hc) if hc else None, dict(headline=hd) if hd else None)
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
