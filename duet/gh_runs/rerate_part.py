"""Re-rate an Overseer V2 part in its own material (the coordinator, 6 Dec: Spark's spools and split, every V2 printed part re-rated
on the merged frame, current pick or drawn, none regrown). One GitHub job each; the nodes use rerate_node.py, this does the rest.

Part: the drone built as committed (duet/overseer/design.py, so v2.py's materials), the part's setup on the requirement
(topo_prep.py --req, the pass7 / pass9 recipe, in the part's own material), then topo_rate.py at h 1.0 on the drawn part (the
setup's orig.stl) or on a pick (its run's setup-frame mesh, turned from the pick's pass into this setup's frame).
    python3 duet/gh_runs/rerate_part.py --part pod2 [--pick duet/overseer/topo_runs/pod2/pass5h_g100/pod2.stl --pick-pass pass5h] --out <dir>
System: the drone built as committed, then duet/tests/run_struct.py (T1 mass and CG, T3 static frame with the print-layer rule,
T5 modes) and the landing (duet/tests/landing.py v1; duet/tools/landing30.py, the requirement's 30 cm drop) on that build.
    python3 duet/gh_runs/rerate_part.py --system --out <dir>
Writes <out>/rerate.json (and rate.json, setup.json for a part; struct.json, landing_v1.json, landing30.json for the system)."""
import os, sys, json, shutil, argparse, subprocess, time

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
PREP = ["--req", "--slide-first", "--body-room", "8", "--room-grow", "3", "--room", "core=16,10", "--room", "head=12,6", "--h", "core=2.3",
        "--h", "head=2.15", "--h", "rearstop=1.0", "--clip", "core=7", "--lining", "core=0.5", "--lining", "head=0.5", "--patch-fit",
        "--hold-depth", "3"]
LAYER = 0.5 / 0.585          # topo_verdict's layer rule: the engine's Zt = 0.5 Xt read at the frame model's 0.585


def run(cmd, env, log):
    t0 = time.time()
    p = subprocess.run([str(c) for c in cmd], cwd=ROOT, env=env, capture_output=True, text=True)
    open(log, "a").write(f"$ {' '.join(map(str, cmd))}\n{p.stdout[-20000:]}{p.stderr[-20000:]}\nrc {p.returncode} {time.time() - t0:.0f} s\n")
    print(p.stdout[-3000:], p.stderr[-3000:], f"rc {p.returncode}", flush=True)
    return p.returncode


def build(work, env, log):
    code = ("import sys; sys.path[:0] = ['.', 'duet']\nfrom duet.overseer import design as DS\n"
            f"D, p = DS.main(DS.P, outdir={work!r}, quiet=True)\nm, cg = D.mass_cg()\nprint('BUILT', round(m, 1), [round(float(x), 2) for x in cg])\n")
    return run([sys.executable, "-c", code], env, log)


def part(a, env, work, log):
    pas = "pmat"
    cmd = [sys.executable, "-u", "duet/overseer/topo_prep.py", "--pass", pas, "--only", a.part, "--build", work] + PREP
    if a.part == "plate1":
        cmd.append("--plates")
    rc = run(cmd, env, log)
    sd = os.path.join(ROOT, "duet/overseer/topo", pas, a.part)
    if rc or not os.path.exists(os.path.join(sd, "setup.json")):
        return dict(part=a.part, ok=False, why=f"setup failed (rc {rc})")
    js = json.load(open(os.path.join(sd, "setup.json")))
    shutil.copy(os.path.join(sd, "setup.json"), os.path.join(a.out, "setup.json"))
    mesh = ""
    if a.pick:
        import numpy as np, trimesh
        R_old = np.asarray(json.load(open(os.path.join(ROOT, "duet/overseer/topo", a.pick_pass, a.part, "setup.json")))["R_drone_to_print"], float)
        R_new = np.asarray(js["R_drone_to_print"], float)
        t = trimesh.load(os.path.join(ROOT, a.pick), force="mesh")
        T = np.eye(4); T[:3, :3] = R_new @ R_old.T; t.apply_transform(T)
        mesh = os.path.join(work, f"{a.part}_pick.stl"); t.export(mesh)
    cmd = [sys.executable, "-u", "duet/overseer/topo_rate.py", a.part, "--pass", pas, "--h", str(a.h), "--tag", "mat", "--mem-gb", "12",
           "--copy-to", os.path.join(a.out, "rate.json")] + (["--mesh", mesh] if mesh else [])
    rc = run(cmd, env, log)
    rj = os.path.join(a.out, "rate.json")
    if not os.path.exists(rj):
        return dict(part=a.part, ok=False, why=f"rating failed (rc {rc})", material=js.get("material"))
    r = json.load(open(rj))
    lay = max((max(float(x.get("inlayer") or 0), float(x.get("across") or 0) * LAYER), x["case"]) for x in r["rows"])
    return dict(part=a.part, ok=True, material=js.get("material"), mesh=a.pick or "drawn (the build's part, setup orig.stl)", h=a.h,
                worst=r.get("worst"), worst_case=r.get("worst_case"), passed=r.get("passed"), fail=r.get("fail"),
                layer_rule_worst=round(lay[0], 3), layer_rule_case=lay[1], layer_rule_pass=lay[0] <= 1.0,
                measure=env.get("NOX_STRENGTH_MEASURE"), element=env.get("NOX_STRENGTH_ELEMENT"))


def system(a, env, work, log):
    fr, asm = os.path.join(work, "overseer_duet.frame.json"), os.path.join(work, "overseer_duet.assembly.json")
    row = dict(system=True)
    A = json.load(open(asm))
    row.update(mass_g=A.get("mass_total_g"), cg=A.get("cg"), materials={p["name"]: p.get("material") for p in A["parts"] if p.get("printed")})
    row["struct_rc"] = run([sys.executable, "duet/tests/run_struct.py", fr, asm, "--out", os.path.join(a.out, "struct.json"), "--no-chart"], env, log)
    row["landing_v1_rc"] = run([sys.executable, "duet/tests/landing.py", fr, asm, "--out", os.path.join(a.out, "landing_v1.json")], env, log)
    row["landing30_rc"] = run([sys.executable, "duet/tools/landing30.py", fr, asm, "--out", os.path.join(a.out, "landing30.json")], env, log)
    for k, f in (("landing_v1", "landing_v1.json"), ("landing30", "landing30.json")):
        p = os.path.join(a.out, f)
        if os.path.exists(p):
            row[k] = json.load(open(p)).get("summary")
    p = os.path.join(a.out, "struct.json")
    if os.path.exists(p):
        S = json.load(open(p))
        row["struct_headline"] = S.get("headline") or {k: S[k] for k in list(S)[:8]}
    row["ok"] = row["struct_rc"] == 0 and row["landing_v1_rc"] == 0
    return row


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--part", default="")
    ap.add_argument("--pick", default="", help="the pick's setup-frame mesh (its run's <part>.stl); none: the drawn part")
    ap.add_argument("--pick-pass", default="", help="the pass the pick was grown on (its setup's R_drone_to_print)")
    ap.add_argument("--system", action="store_true")
    ap.add_argument("--h", type=float, default=1.0)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    os.chdir(ROOT)
    env = dict(os.environ)
    for v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
        env.setdefault(v, "1")
    os.makedirs(a.out, exist_ok=True)
    work = os.path.join(ROOT, "duet/gh_runs/work", f"rmat_{a.part or 'system'}")
    os.makedirs(work, exist_ok=True)
    log = os.path.join(a.out, "rerate.log")
    if a.system:                                   # (a part's build is topo_prep's own)
        rc = build(work, env, log)
        row = system(a, env, work, log) if rc == 0 else dict(part="system", ok=False, why=f"build failed (rc {rc})")
    else:
        row = part(a, env, work, log)
    json.dump(row, open(os.path.join(a.out, "rerate.json"), "w"), indent=1, default=float)
    print("RERATE", json.dumps(row, default=float)[:4000], flush=True)
    sys.exit(0 if row.get("ok") else 1)


if __name__ == "__main__":
    main()
