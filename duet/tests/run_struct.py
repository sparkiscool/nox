"""Duet structural tests T1 to T5 on one design: python3 duet/tests/run_struct.py <frame.json> <assembly.json> --out <results.json>

T1 mass and CG (tests/propulsion.py t1: the repo's tools/system_check.py mass_cg + balance on the manifest, with the cg frame
check and mass_extras), T2 propulsion (t2: tests/motor_tables.json from the research file), T3 static frame (frame.t3, the full
case set: 35 g crash 14 directions, 6 g flat, 6 g rough +-20 deg, 6 g side, the corner hits), T4 impact energy (impact.t4,
pinned Euler as T3; the alignment-chart K as an info run), T5 modes (frame.t5, plus the free-free modes that sit in the rotor
bands from T2). The headline block lists every compared metric with its tag and which way is better.
Tags: M mesh, C CAD, E estimate. Frame-model outputs are E (the repo's tag for them is F: frame model on C geometry and E masses).
"""
import os
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")
import sys, json, time, argparse
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import frame as F           # noqa: E402
import impact as IM         # noqa: E402
import propulsion as PR     # noqa: E402


def H(value, tag, better, unit, **kw):
    d = dict(value=value, tag=tag, better=better, unit=unit); d.update(kw); return d


def _r(x, n=3):
    if isinstance(x, (float, np.floating)):
        return round(float(x), n)
    if isinstance(x, dict):
        return {k: _r(v, n) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_r(v, n) for v in x]
    if isinstance(x, np.ndarray):
        return _r(x.tolist(), n)
    if isinstance(x, np.integer):
        return int(x)
    return x


def bands_check(freqs, ex, margin=0.15):
    """modes inside a rotor band widened by the margin (research 3.3: keep 15 % away), hover to full thrust"""
    out = []
    if not ex or ex.get("hover_1P") is None:
        return out
    bands = [("1P", ex["hover_1P"], ex.get("max_1P") or ex["hover_1P"]), ("blade pass", ex["hover_blade_pass"], ex.get("max_blade_pass") or ex["hover_blade_pass"])]
    for f in freqs:
        for nm, lo, hi in bands:
            if lo * (1 - margin) <= f <= hi * (1 + margin):
                out.append(dict(hz=f, band=nm, band_hz=[round(lo, 1), round(hi, 1)]))
    return out


def run(frame_path, assembly_path, log=print, chart=True, wash=None, layers=True):
    t0 = time.time()
    data = json.load(open(frame_path)); man = json.load(open(assembly_path))
    model = F.Model(data, layers=layers, assembly=assembly_path)   # the print-layer rule (frame.py doc), orientations from the assembly
    res = dict(design=data.get("name"), frame=os.path.abspath(frame_path), assembly=os.path.abspath(assembly_path),
               generated=time.strftime("%Y-%m-%d %H:%M"),
               tags="M mesh, C CAD, E estimate; frame-model results E (the repo's F), on C geometry and E masses",
               frame_note=data.get("note"), layer_rule=dict(on=model.layers_on, note=model.layer_note, rule=F.LAYER_RULE))
    # T1, T2
    r1 = PR.t1(assembly_path, man); res["T1"] = r1
    mass = r1["mass_g"]["value"]
    if wash:                                      # the measured T7 downwash loss replaces the fixed cage factor (2 Dec: hover counts
        W = json.load(open(wash))                 # the thrust each design's own frame blocks, the same model on every design)
        loss = float(W["t7"]["loss_pct"]["value"]) / 100.0
        man.setdefault("propulsion", {})["cage_thrust_factor"] = round(1.0 / (1.0 - loss), 4)
    r2 = PR.t2(man, mass); res["T2"] = r2
    if wash:
        r2["cage_thrust_factor_source"] = f"T7 downwash {100 * loss:.2f} % (measured, {os.path.basename(wash)}): 1 / (1 - loss)"
    res["frame_model_mass_g"] = dict(value=round(model.total_mass, 1), tag="E", vs_T1_pct=round(100 * (model.total_mass / mass - 1), 1),
                                     note="the frame model's own lumped masses (T3 to T5 load with these)")
    log(f"  T1 {mass:.0f} g, CG {r1['cg_offset_horizontal_mm']['value']} mm off; T2 T/W {r2.get('thrust_to_weight', {}).get('value')}, "
        f"hover {r2.get('hover_power_W', {}).get('value')} W {r2.get('hover_time_min', {}).get('value')} min")
    # T3
    r3 = F.t3(model, "full"); res["T3"] = _r(r3)
    w = r3["worst_util"]
    log(f"  T3 worst {w['value']:.3f} ({w['check']}: {w['detail'].get('member', w['detail'].get('spring', w['detail'].get('part')))}, {w['detail'].get('case', '')[:60]})")
    # T4
    r4 = IM.t4(model, "pinned"); res["T4"] = _r(r4)
    log(f"  T4 v_survive min {r4['v_survive_min_mps']['value']:.2f} m/s ({r4['v_survive_min_mps']['failure']['check']} {r4['v_survive_min_mps']['failure']['where']}), "
        f"mean {r4['v_survive_mean_mps']:.2f}; corners {r4.get('corners', {}).get('v_survive_min_mps')}")
    if chart:
        rc = IM.t4(model, "chart", corners=False)
        res["T4_chart_info"] = dict(note="every member's Euler load from its alignment-chart K (rigid sockets K 0.5, soft sockets from k_theta); info only, the gate is the pinned run",
                                    v_survive_min_mps=_r(rc["v_survive_min_mps"]), v_survive_mean_mps=rc["v_survive_mean_mps"])
    # T5
    r5 = F.t5(model); res["T5"] = _r(r5)
    ex = (r2.get("excitation_hz") or {}).get("value") if r2.get("applies", True) else None
    res["T5"]["modes_in_rotor_bands"] = bands_check(r5["free_free_hz"], ex)
    res["T5"]["rotor_bands"] = ex
    log(f"  T5 first elastic {r5['first_elastic_hz']} Hz; sensors " + ", ".join(f"{s['name'][:20]} {s.get('first_mode_hz')}" for s in r5.get("sensors", [])))
    # headline
    hd = {}
    hd["T1 mass_g"] = H(mass, r1["mass_g"]["tag"], "lower", "g")
    hd["T1 cg_offset_mm"] = H(r1["cg_offset_horizontal_mm"]["value"], r1["mass_g"]["tag"], "lower", "mm", tol=r1["cg_offset_horizontal_mm"]["tol_mm"])
    if r2.get("applies", True):
        hd["T2 thrust_to_weight"] = H(r2["thrust_to_weight"]["value"], "E", "higher", "")
        hd["T2 hover_throttle"] = H(r2["hover_throttle"]["value"], "E", "lower", "")
        hd["T2 hover_power_W"] = H(r2["hover_power_W"]["value"], "E", "lower", "W")
        hd["T2 hover_current_A"] = H(r2["hover_current_A"]["value"], "E", "lower", "A")
        hd["T2 hover_time_min"] = H(r2["hover_time_min"]["value"], "E", "higher", "min")
    hd["T3 worst_util"] = H(round(w["value"], 3), "E", "lower", "", check=w["check"], detail=w["detail"])
    core = [c for c in r3["cases"] if c["kind"] in ("crash", "landing")]
    if core:
        cw = max(core, key=lambda c: c["util_max"])
        hd["T3 worst_util_crash_and_flat"] = H(round(cw["util_max"], 3), "E", "lower", "", case=cw["name"],
                                               note="the 14 crash directions and the flat landing only (the case set both repo models run)")
    for k, v in r3["worst"].items():
        hd[f"T3 {k}"] = H(_r(v["value"]), "E", "lower", "", **{q: _r(x) for q, x in v.items() if q != "value"})
    if r3.get("deformation_max_mm"):
        hd["T3 deformation_max_mm"] = H(r3["deformation_max_mm"]["value"], "E", "lower", "mm", case=r3["deformation_max_mm"]["case"],
                                        note=r3["deformation_max_mm"]["note"])
    hd["T3 deflection_max_mm"] = H(_r(r3["deflection_max_mm"]["value"] if isinstance(r3["deflection_max_mm"], dict) else r3["deflection_max_mm"]), "E", "lower", "mm")
    hd["T4 v_survive_min_mps"] = H(r4["v_survive_min_mps"]["value"], "E", "higher", "m/s", case=r4["v_survive_min_mps"]["case"],
                                   failure=_r(r4["v_survive_min_mps"]["failure"]))
    hd["T4 v_survive_mean_mps"] = H(r4["v_survive_mean_mps"], "E", "higher", "m/s")
    if r4.get("corners"):
        hd["T4 corner_v_survive_min_mps"] = H(r4["corners"]["v_survive_min_mps"], "E", "higher", "m/s", case=r4["corners"]["case"])
    a = r4["at_v_ref_worst"]
    hd["T4 decel_g_max_at_3mps"] = H(a["decel_g_max"], "E", "lower", "g", note="quasi-static: the frame's load factor")
    hd["T4 peak_node_force_N_at_3mps"] = H(a["peak_node_force_N_max"], "E", "lower", "N")
    bd = {}
    for r in r4["directions"]:
        for b, g in (r["at_v_ref"].get("body_decel_g") or {}).items():
            bd[b] = max(bd.get(b, 0.0), g)
    for b, g in bd.items():
        hd[f"T4 body_decel_g_max_at_3mps {b}"] = H(g, "E", "lower", "g")
    hd["T5 first_elastic_hz"] = H(r5["first_elastic_hz"], "E", "higher", "Hz")
    pods = [p for p in r5.get("pods", []) if p.get("first_mode_hz")]
    if pods:
        hd["T5 pod_first_mode_min_hz"] = H(min(p["first_mode_hz"] for p in pods), "E", "higher", "Hz")
        hd["T5 pod_thrust_defl_max_mm_per_N"] = H(max(p.get("thrust_defl_mm_per_N") or 0.0 for p in pods), "E", "lower", "mm/N")
    else:
        hd["T5 pod_first_mode_min_hz"] = H(None, "E", "higher", "Hz", note="pods rigid with the core in this model")
    ss = [s for s in r5.get("sensors", []) if s.get("first_mode_hz")]
    if ss:
        s = min(ss, key=lambda s: s["first_mode_hz"])
        hd["T5 sensor_first_mode_min_hz"] = H(s["first_mode_hz"], "E", "higher", "Hz", sensor=s["name"], pass_=all(x.get("pass") for x in ss))
    hd["T5 modes_in_1P_band"] = H(sum(1 for b in res["T5"]["modes_in_rotor_bands"] if b["band"] == "1P"), "E", "lower", "count",
                                  note="free-free modes within 15 % of the 1P band (hover to full thrust, T2's rpm)")
    res["headline"] = _r(hd)
    res["seconds"] = round(time.time() - t0, 1)
    return res


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("frame"); ap.add_argument("assembly"); ap.add_argument("--out", required=True)
    ap.add_argument("--no-chart", action="store_true", help="skip the T4 alignment-chart info run")
    ap.add_argument("--wash", help="a run_mesh result (.mesh.json): T2 hover uses its measured T7 downwash loss")
    ap.add_argument("--no-layers", action="store_true", help="every socket at its in-plane capacity (the print-layer rule off)")
    a = ap.parse_args()
    r = run(a.frame, a.assembly, chart=not a.no_chart, wash=a.wash, layers=not a.no_layers)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    json.dump(r, open(a.out, "w"), indent=1, default=float)
    print(f"wrote {a.out} ({r['seconds']} s)")
