"""Box pass (Spark 3 Dec): build one Scout shape variant and measure it the way weight_ladder.json rows are measured.

python3 -m duet.scout.shapes <key> <outdir> [ENV=value ...]
  builds design.py with the given env (DUET_SHAPE, DUET_ROOF, DUET_P ...) into <outdir>, then the T6 gates (cage first, probes,
  shell, balance, fit; no ball probe) and T7 downwash (run_mesh --only t6,t7 --fit --no-sphere, under the heavy lock), the frame
  tests with that wash (run_struct --wash), the sensors inside the cage hull (tests/inside.py, also written to
  duet/results/sensors/shape_scout_<key>.json for the page's outline drawing), the camera ball probe (tests/ball_sensor.py) and
  the swap / feet checks (scout/swapcheck.py); prints and writes <outdir>/row.json with the ladder's fields. T8 (solid, bed)
  runs on the kept build (WEIGHT.md "Final checks").
"""
import json, os, re, subprocess, sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SENS = '["camera Arducam 12MP (metal case)","flow MTF-02P"]'
ENV1 = dict(OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1", MKL_NUM_THREADS="1")


def sh(cmd, env=None, lock=False):
    e = dict(os.environ, **ENV1, **(env or {}))
    if lock:
        cmd = ["flock", "/tmp/claude-0/heavy.lock"] + cmd
    r = subprocess.run(cmd, cwd=ROOT, env=e, capture_output=True, text=True)
    if r.returncode:
        sys.stderr.write(r.stdout[-3000:] + r.stderr[-3000:])
        raise SystemExit(f"failed: {' '.join(cmd)}")
    return r.stdout


def measure(key, out, env):
    os.makedirs(out, exist_ok=True)
    env = dict(env); lay = ["--no-layers"] if env.pop("NO_LAYERS", None) else []   # NO_LAYERS=1: the frame model without
    log = sh([sys.executable, "-m", "duet.scout.design"], dict(env, DUET_SCOUT_OUT=out))     # the print-layer rule (as before 3 Dec)
    am, fr = os.path.join(out, "scout_duet.assembly.json"), os.path.join(out, "scout_duet.frame.json")
    sh([sys.executable, "duet/tests/run_mesh.py", am, "--frame", fr, "--only", "t6,t7", "--fit", "--no-sphere", "--out", os.path.join(out, "t7.json")],
       lock=True)
    sh([sys.executable, "duet/tests/run_struct.py", fr, am, "--wash", os.path.join(out, "t7.json"), "--out", os.path.join(out, "struct.json")] + lay)
    os.makedirs(os.path.join(ROOT, "duet/results/sensors"), exist_ok=True)
    ins = os.path.join(ROOT, f"duet/results/sensors/shape_scout_{key}.json")
    sh([sys.executable, "duet/tests/inside.py", am, SENS, ins])
    sh([sys.executable, "duet/scout/swapcheck.py", am, os.path.join(out, "swap.json")])
    sh([sys.executable, "duet/tests/ball_sensor.py", am, '["camera Arducam 12MP (metal case)"]', os.path.join(out, "ball.json")])
    A, F = json.load(open(am)), json.load(open(fr))
    J = json.load(open(os.path.join(out, "t7.json"))); W = J["t7"]["detail"]; T6 = J["t6"]["t6"]
    B = list(json.load(open(os.path.join(out, "ball.json"))).values())[0]
    fit = re.search(r"fit ([0-9.]+) mm³ \([A-Z]\)(?: \((.*?)\))?( FAIL)?, bbox", T6["summary"])
    S = json.load(open(os.path.join(out, "struct.json")))
    I = json.load(open(ins))["sensors"]
    X = json.load(open(os.path.join(out, "swap.json")))
    t4 = S["T4"]; dirs = {tuple(d["dir"]): d["v_survive_mps"] for d in t4["directions"]}
    up = [v for d, v in dirs.items() if d[2] > 0.1]
    split = {}
    for p in A["parts"]:
        g = p.get("group")
        if p.get("role") == "cage" and g == "carbon":
            g = "cage rods"
        if g in ("cage nodes", "crush domes", "pods", "core", "cage rods"):
            split[g] = round(split.get(g, 0.0) + p["mass_g"], 1)
    kinds = F["node_kinds"]
    row = dict(step=key, shape=key, mass=S["T1"]["mass_g"]["value"], hover=S["T2"]["hover_time_min"]["value"],
               wash=W["loss_pct"], wash_below=W["loss_below_pct"], wash_above=W["loss_above_pct"],
               crash_min=t4["v_survive_min_mps"]["value"], crash_mean=round(t4["v_survive_mean_mps"], 3),
               crash_corner=t4.get("corners", {}).get("v_survive_min_mps"), crash_top=dirs.get((0.0, 0.0, 1.0)),
               crash_up_diag=min(up) if up else None, crash_worst_case=t4["v_survive_min_mps"].get("failure", {}).get("where"),
               first_mode_hz=S["T5"]["first_elastic_hz"],
               camera_hz=next(s["first_mode_hz"] for s in S["T5"]["sensors"] if s["name"] == "camera"),
               t3_worst=round(S["T3"]["worst_util"]["value"], 3),
               members=len(F["members"]), cage_nodes=sum(1 for k in kinds if k == "cage"), domes=sum(1 for k in kinds if k == "bumper"),
               cage_mass=round(sum(p["mass_g"] for p in A["parts"] if p.get("role") == "cage"), 1), cage_split=split,
               camera_inside_mm=I["camera Arducam 12MP (metal case)"]["depth_mm"], flow_inside_mm=I["flow MTF-02P"]["depth_mm"],
               drop_clear_mm=X["drop"]["clear_mm"], feet_margin_mm=X["feet"]["margin_mm"], floor_domes=X["feet"]["floor_domes"],
               rod_clearance_mm=A["rod_clearance_min"]["mm"], cg_mm=S["T1"]["cg_offset_horizontal_mm"]["value"],
               t6_gates=T6["pass_gates"], cage_first_mm=T6["cage_first"]["margin_mm"]["value"],
               probe_failures=T6["probes"]["n_fail"], probe_margin_mm=T6["probes"]["margin_mm"]["value"],
               probe_worst_part=T6["probes"]["worst"]["part"], shell_closed=T6["shell"]["closed"], shell_gap_pct=round(100 * T6["shell"]["gap_share"], 2),
               shell_mirror=bool(T6["shell"]["mirror"]["node_err_mm"] <= 0.5 and T6["shell"]["mirror"]["rods_unmatched"] == 0),
               fit_mm3=float(fit.group(1)) if fit else None, fit_pair=fit.group(2) if fit else None, fit_pass=not (fit and fit.group(3)),
               camera_ball_mm=B["r_mm"] if B else None, env=env,
               stance=X.get("stance"), dome_contact=X.get("contact"), flow_field=X.get("flow_field"),
               landing_util=max((c["util_max"] for c in S["T3"]["cases"] if c["kind"] in ("landing", "rough")), default=None),
               crash_side=min((v for d, v in dirs.items() if abs(d[2]) < 0.1), default=None),
               crash_bottom=min((v for d, v in dirs.items() if d[2] < -0.1), default=None),
               crash_bottom_corner=min((c["v"] for c in t4.get("corners", {}).get("cases", []) if " on UB" in c["name"]), default=None),
               layer_rule=bool((S.get("layer_rule") or {}).get("on")), build_log=log.strip().splitlines()[-16:])
    json.dump(row, open(os.path.join(out, "row.json"), "w"), indent=1)
    return row


if __name__ == "__main__":
    key, out = sys.argv[1], os.path.abspath(sys.argv[2])
    env = dict(a.split("=", 1) for a in sys.argv[3:])
    r = measure(key, out, env)
    print(json.dumps({k: v for k, v in r.items() if k != "build_log"}))
