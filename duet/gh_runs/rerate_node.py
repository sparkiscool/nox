"""Re-rate a picked node on the frame as committed (the coordinator, 6 Dec: the rear frame changed, the carrier no longer carries the
cage, and the picks were rated on the old frame). One GitHub job: the node's setup built on a nose layout and room variant
(duet/tools/nose_layout.py, as node_job.py builds it), then duet/tools/node_req_check.py on every case at h 1.0 with the strength
measure in the environment (vm:1.54 on the im brick), on the picked mesh (drone frame) or, with no mesh, the drawn node.
    python3 duet/gh_runs/rerate_node.py --part B3 --variant full26 --layout Bx.cf.L_T7_T0 [--drone <drone-frame stl>] --out <dir>
Writes <out>/req_check.json, <out>/rerate.json (the families, pass, the mesh rated) and <out>/setup (the setup it was rated on)."""
import os, sys, json, glob, shutil, argparse, subprocess

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--part", required=True)
    ap.add_argument("--variant", required=True)
    ap.add_argument("--layout", required=True)
    ap.add_argument("--drone", default="", help="the pick's drone-frame mesh (none: the drawn node, the setup's orig.stl)")
    ap.add_argument("--h", type=float, default=1.0)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    os.chdir(ROOT)
    env = dict(os.environ)
    for v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
        env.setdefault(v, "1")
    pas = f"rq_{a.variant}_{a.layout}"
    work = os.path.join(ROOT, "duet/gh_runs/work", f"rerate_{a.part}_{pas}")
    os.makedirs(work, exist_ok=True); os.makedirs(a.out, exist_ok=True)
    if "_nd" in a.variant:                      # the bare top ring's seat room (node_job.seats)
        sys.path[:0] = [ROOT, os.path.join(ROOT, "duet"), os.path.join(ROOT, "duet/gh_runs")]
        import node_job
        node_job.seats()
    r = subprocess.run([sys.executable, "duet/tools/nose_layout.py", a.layout, "--parts", a.part, "--plan", f"{a.variant}={a.part}",
                        "--build", work, "--out", os.path.join(work, "layout"), "--no-drawn", "--no-field"], env=env)
    sd = os.path.join("duet/overseer/topo", pas, a.part)
    if r.returncode or not os.path.exists(os.path.join(sd, "setup.json")):
        json.dump(dict(part=a.part, ok=False, why=f"setup failed (rc {r.returncode})"), open(os.path.join(a.out, "rerate.json"), "w"), indent=1)
        sys.exit(1)
    shutil.copytree(sd, os.path.join(a.out, "setup"), dirs_exist_ok=True)
    cmd = [sys.executable, "duet/tools/node_req_check.py", sd, "--h", str(a.h), "--out", os.path.join(a.out, "req_check.json")]
    if a.drone:
        cmd += ["--drone", a.drone]
    r = subprocess.run(cmd, env=env, capture_output=True, text=True)
    open(os.path.join(a.out, "req_check.log"), "w").write(r.stdout[-20000:] + r.stderr[-20000:])
    rq = json.load(open(os.path.join(a.out, "req_check.json"))) if os.path.exists(os.path.join(a.out, "req_check.json")) else {}
    fam = {f: x.get("index") for f, x in (rq.get("families") or {}).items()}
    worst = {f: x.get("case") for f, x in (rq.get("families") or {}).items() if not x.get("pass", True)}
    row = dict(part=a.part, variant=a.variant, layout=a.layout, mesh=a.drone or "drawn (setup orig.stl)", h=a.h, rc=r.returncode,
               families=fam, passes=rq.get("passes"), failing=worst, strength_fail=rq.get("strength_fail"),
               measure=env.get("NOX_STRENGTH_MEASURE"), element=env.get("NOX_STRENGTH_ELEMENT"))
    json.dump(row, open(os.path.join(a.out, "rerate.json"), "w"), indent=1, default=float)
    print("RERATE", json.dumps(row, default=float))


if __name__ == "__main__":
    main()
