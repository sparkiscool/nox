"""The assembled drone with every node's pick in place at once (the requirement's assembled landing, the coordinator 5 Dec): the
frame and assembly of a build with each pick's mass change and print direction put in (node_landing.variant, one node and its
mirror twin after another), then the requirement's drop (landing30.py: v2 dynamic at 30 cm, no corners) and, with --v1, today's
model. Every number F.
    python3 duet/tools/nodes_assembled.py --base /tmp/rr_overseer_bare --pick B1=duet/overseer/topo_runs/B1/rq_full26_q100 ...
        [--out duet/overseer/topo/nodes_assembled.json] [--v1]
"""
import os, sys, json, argparse, subprocess, tempfile, time

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, "duet", "tools")); sys.path.insert(0, ROOT)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--base", required=True, help="a build dir holding overseer_duet.frame.json and .assembly.json")
    ap.add_argument("--pick", action="append", default=[], help="NODE=run folder")
    ap.add_argument("--out", default="")
    ap.add_argument("--v1", action="store_true")
    a = ap.parse_args()
    import node_landing as NL
    tmp = tempfile.mkdtemp(prefix="nodes_assembled_")
    NL.BASE["overseer"] = os.path.join(os.path.abspath(a.base), "overseer_duet")
    infos = []
    for k, pk in enumerate(a.pick):
        node, run = pk.split("=", 1)
        step = os.path.join(tmp, f"s{k}"); os.makedirs(step)
        fp, ap_, info = NL.variant("overseer", node, run, step, "x")
        os.replace(fp, os.path.join(step, "overseer_duet.frame.json")); os.replace(ap_, os.path.join(step, "overseer_duet.assembly.json"))
        NL.BASE["overseer"] = os.path.join(step, "overseer_duet")
        infos.append(info)
        print(node, {x: info.get(x) for x in ("mass_change_g", "print_down", "twin")}, flush=True)
    fp, asm = NL.BASE["overseer"] + ".frame.json", NL.BASE["overseer"] + ".assembly.json"
    env = dict(os.environ, OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1", MKL_NUM_THREADS="1")
    res = dict(base=a.base, picks=infos, frame=fp)
    t0 = time.time(); oj = os.path.join(tmp, "l30.json")
    p = subprocess.run(["nice", "-n", "15", sys.executable, os.path.join(ROOT, "duet/tools/landing30.py"), fp, asm, "--out", oj],
                       cwd=ROOT, env=env, capture_output=True, text=True)
    if p.returncode == 0:
        r = json.load(open(oj))
        res["l30"] = dict(r["summary"], mass_g=r["mass_g"], sockets_top=r["sockets"][:12], cases=r["cases"])
    else:
        res["l30_err"] = p.stderr[-800:]
    if a.v1:
        oj = os.path.join(tmp, "v1.json")
        p = subprocess.run(["nice", "-n", "15", sys.executable, os.path.join(ROOT, "duet/tests/landing.py"), fp, asm, "--out", oj],
                           cwd=ROOT, env=env, capture_output=True, text=True)
        if p.returncode == 0:
            r = json.load(open(oj)); res["v1"] = {k: r["summary"].get(k) for k in ("worst_cm", "worst_case", "worst_fail", "flat_cm")}
        else:
            res["v1_err"] = p.stderr[-800:]
    res["s"] = round(time.time() - t0)
    if a.out:
        json.dump(res, open(a.out, "w"), indent=1, default=float)
    print(json.dumps({k: (res.get(k) if k != "l30" else {x: res["l30"].get(x) for x in ("worst_u", "worst_case", "worst_fail", "passes", "mass_g")})
                      for k in ("l30", "v1", "l30_err", "v1_err", "s") if k in res}), flush=True)


if __name__ == "__main__":
    main()
