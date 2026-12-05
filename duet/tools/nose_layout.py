"""The Overseer's nose layout candidates for NA and a layout's node setups (5 Dec; the coordinator: option B, the split braced to
T0 / B7, and the lightest local change that brings NA's +x wall hit under 1.0 with its handling under 1). v2.ROW29 is patched in this
process only, then one build, the requirement's node setups (duet/tools/req_prep.py: passes rq_drawn_<layout> and
rq_<variant>_<layout>), each drawn part rated on the requirement (duet/tools/node_req_check.py at its setup's grid), the L2's field
on the real meshes (duet/tests/l2_field.py) and the build's mass, CG and checks -> <out>/layout.json.
    python3 duet/tools/nose_layout.py <layout> --parts NA,S0 [--plan "full26_b7x=B7"] --build <dir> [--out <dir>] [--no-drawn]
        [--no-rate] [--no-field]
Layout letters: B the split S0 / S6 at the middle of NA-B0 / NA-B6, braced to T0 / T7 and B7 (3 mm, 9 mm sockets); N full collars
to the centre on NA (and on S0 / S6 with B): no slim neck, which carries the socket's moment (design.bn NECK_AT); x the committed
layout (B7's 30 mm rim sockets, v2.RIM_SEC: a name only). Spark kept B (5 Dec): v2.py builds it, so B patches nothing now. The screen on the bare build (5 Dec, F unless tagged): today's NA
handling 1.426 (NA-B6's middle), hit 0.718; A, NA-B0 / B6 sockets 22.5 deep: handling 2.43 (the print direction turned); B: handling
0.947, +x wall hit 1.03; C, NA-B0 / B6 in 6 x 4: hit 1.15, handling 1.04."""
import os, sys, json, time, argparse, subprocess
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "duet")); sys.path.insert(0, os.path.join(ROOT, "duet", "tools"))


def patch(layout):
    from duet.overseer import v2 as V2
    R = V2.ROW29
    split = "B" in layout
    if split and "S0" not in R["NOSE"]:      # the split is committed in v2.py since 5 Dec (Spark kept option B): then B is a name
        NA = np.asarray(V2.NA, float); B0 = np.asarray(V2.B0, float)
        S0 = tuple(float(x) for x in NA + 0.5 * (B0 - NA)); S6 = (S0[0], -S0[1], S0[2])
        R["NOSE"] = {"NA": V2.NA, "S0": S0, "S6": S6}
        R["NO_DOME"] = tuple(R["NO_DOME"]) + ("S0", "S6")
        add = [m for m in R["ADD"] if tuple(m[:2]) not in (("NA", "B0"), ("NA", "B6"))]
        add += [("NA", "S0", "rod3d", "cage"), ("S0", "B0", "rod3d", "cage"), ("S0", "T0", "rod3d", "cage"), ("S0", "B7", "rod3d", "cage"),
                ("NA", "S6", "rod3d", "cage"), ("S6", "B6", "rod3d", "cage"), ("S6", "T7", "rod3d", "cage"), ("S6", "B7", "rod3d", "cage")]
        R["ADD"] = tuple(add)
    if "N" in layout:
        R["NECK_AT"] = dict(R.get("NECK_AT", {}), NA=None, **({"S0": None, "S6": None} if split else {}))
    bad = set(layout) - set("BNx")
    if bad:
        raise SystemExit(f"layout letters? {sorted(bad)}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("layout")
    ap.add_argument("--parts", required=True, help="the drawn pass's parts")
    ap.add_argument("--plan", default="", help="variant=part,...;... (req_prep --plan)")
    ap.add_argument("--build", required=True)
    ap.add_argument("--out", default="", help="ratings, field and layout.json (default the drawn pass's folder)")
    ap.add_argument("--no-rate", action="store_true")
    ap.add_argument("--no-drawn", action="store_true", help="the plan's passes only (no drawn pass, so no ratings)")
    ap.add_argument("--no-field", action="store_true")
    a = ap.parse_args()
    for v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
        os.environ.setdefault(v, "1")
    os.chdir(ROOT)
    patch(a.layout)
    import req_prep
    t0 = time.time()
    sys.argv = ["req_prep.py", a.parts, "--plan", a.plan, "--build", a.build, "--sfx", f"_{a.layout}"] + (["--no-drawn"] if a.no_drawn else [])
    req_prep.main()
    out = a.out or os.path.join(ROOT, "duet/overseer/topo", f"rq_drawn_{a.layout}")
    os.makedirs(out, exist_ok=True)
    A = json.load(open(os.path.join(a.build, "overseer_duet.assembly.json")))
    res = dict(layout=a.layout, parts=a.parts, plan=a.plan, prep_s=round(time.time() - t0), mass_g=A.get("mass_total_g"), cg=A.get("cg"),
               checks={k: v for k, v in A.get("self_checks", {}).items() if not isinstance(v, (list, dict))},
               neck_at=A.get("design_params", {}).get("NECK_AT"))
    env = dict(os.environ)
    if not (a.no_rate or a.no_drawn):
        res["ratings"] = {}
        for p in a.parts.split(","):
            sd = os.path.join("duet/overseer/topo", f"rq_drawn_{a.layout}", p)
            h = json.load(open(os.path.join(sd, "setup.json")))["h"]
            oj = os.path.join(out, f"rating_{p}.json")
            r = subprocess.run([sys.executable, "duet/tools/node_req_check.py", sd, "--h", str(h), "--out", oj], env=env,
                               capture_output=True, text=True)
            line = [x for x in (r.stdout + r.stderr).splitlines() if x.startswith(p + ":")]
            res["ratings"][p] = dict(rc=r.returncode, line=line[-1] if line else (r.stdout + r.stderr)[-600:],
                                     families={f: x.get("index") for f, x in (json.load(open(oj)).get("families") or {}).items()}
                                     if os.path.exists(oj) else None)
            print(res["ratings"][p]["line"], flush=True)
    fj = os.path.join(out, "l2_field.json")
    r = subprocess.run(["true"]) if a.no_field else subprocess.run([sys.executable, "duet/tests/l2_field.py", os.path.join(a.build, "overseer_duet.assembly.json"), "--out", fj,
                        "--label", f"nose {a.layout}"], env=env, capture_output=True, text=True)
    if a.no_field:
        pass
    elif os.path.exists(fj):
        F = json.load(open(fj)); res["l2_field_blocked_pct"] = {m: F[m]["blocked_pct"] for m in ("normal", "negative") if m in F}
    else:
        res["l2_field_err"] = (r.stdout + r.stderr)[-600:]
    json.dump(res, open(os.path.join(out, "layout.json"), "w"), indent=1, default=float)
    print(json.dumps({k: res.get(k) for k in ("layout", "mass_g", "l2_field_blocked_pct", "prep_s")}), flush=True)


if __name__ == "__main__":
    main()
