"""The Overseer's nose layout candidates for NA and a layout's node setups (5 Dec; the coordinator: option B, the split braced to
T0 / B7, and the lightest local change that brings NA's +x wall hit under 1.0 with its handling under 1). v2.ROW29 is patched in this
process only, then one build, the requirement's node setups (duet/tools/req_prep.py: passes rq_drawn_<layout> and
rq_<variant>_<layout>), each drawn part rated on the requirement (duet/tools/node_req_check.py at its setup's grid), the L2's field
on the real meshes (duet/tests/l2_field.py) and the build's mass, CG and checks -> <out>/layout.json.
    python3 duet/tools/nose_layout.py <layout> --parts NA,S0 [--plan "full26_b7x=B7"] --build <dir> [--out <dir>] [--no-drawn]
        [--no-rate] [--no-field]
Layout letters: B the split S0 / S6 at the middle of NA-B0 / NA-B6, braced to T0 / T7 and B7 (3 mm, 9 mm sockets); N full collars
to the centre on NA (and on S0 / S6 with B): no slim neck, which carries the socket's moment (design.bn NECK_AT); x the committed
layout (B7's 30 mm rim sockets, v2.RIM_SEC: a name only). Spark kept B (5 Dec): v2.py builds it, so B patches nothing now. Fix tokens after a dot (Bx.t0d,
...: duet/tools/nose_layout.py _fix): the T7-T0, RC-T2 and S0 fixes for the nodes no run passed (5 Dec). The screen on the bare build (5 Dec, F unless tagged): today's NA
handling 1.426 (NA-B6's middle), hit 0.718; A, NA-B0 / B6 sockets 22.5 deep: handling 2.43 (the print direction turned); B: handling
0.947, +x wall hit 1.03; C, NA-B0 / B6 in 6 x 4: hit 1.15, handling 1.04."""
import os, sys, json, time, argparse, subprocess
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "duet")); sys.path.insert(0, os.path.join(ROOT, "duet", "tools"))


def _ring(*names):
    """node positions from the committed frame (the top ring and RC have not moved since the split)"""
    F = json.load(open(os.path.join(ROOT, "duet/overseer/overseer_duet.frame.json")))
    P = dict(zip(F["node_names"], F["nodes"]))
    return [np.asarray(P[n], float) for n in names]


TWIN = {"B0": "B6", "B1": "B5", "B2": "B4", "T0": "T7", "T1": "T6", "T2": "T5", "T3": "T4", "S0": "S6", "CML": "CMR"}
TWIN.update({v: k for k, v in list(TWIN.items())})
FAILING = ("T0", "T2", "T3", "B1", "RB", "RC")      # the nodes that failed handling at a long rod's middle after nodes3 (5 Dec)
PD = {"xp": (1.0, 0.0, 0.0), "xn": (-1.0, 0.0, 0.0), "yp": (0.0, 1.0, 0.0), "yn": (0.0, -1.0, 0.0), "zp": (0.0, 0.0, 1.0),
      "zn": (0.0, 0.0, -1.0)}                       # print_down (drone frame): the face that goes on the bed


def _fix(R, tok):
    """one fix token (5 Dec, the nodes that failed every run: T0 on T7-T0, T2 on RC-T2, S0 in the L2's field; NA as built in all)"""
    msec = lambda d: R.__setitem__("MSEC", dict(R["MSEC"], **d))                         # noqa: E731
    nod = lambda d: (R.__setitem__("NOSE", dict(R["NOSE"], **d)), R.__setitem__("NO_DOME", tuple(R["NO_DOME"]) + tuple(d)))  # noqa: E731
    if tok in ("t0d", "t0e", "t0u"):          # T7-T0 (428 mm, the front top): 13.5 deep (as T0-T1), 22.5 deep, a 6 x 4 tube
        msec({"T7-T0": {"t0d": "rod3dL", "t0e": "rod3L", "t0u": "tube64t"}[tok]})
    elif tok == "t0h":                        # T7-T0 out, T0 / T7 to the head mount's top nodes HU+ / HU- (the head as its middle)
        R["DROP"] = tuple(R["DROP"]) + ("T7-T0",)
        R["ADD"] = tuple(R["ADD"]) + (("T0", "HU+", "rod3d", "cage"), ("T7", "HU-", "rod3d", "cage"))
    elif tok == "t0m":                        # a node FT at T7-T0's middle, braced to HU+ / HU- (40 mm, behind the L2's base plane)
        T0, T7 = _ring("T0", "T7")
        nod({"FT": tuple(float(x) for x in (T0 + T7) / 2)})
        R["DROP"] = tuple(R["DROP"]) + ("T7-T0",)
        R["ADD"] = tuple(R["ADD"]) + (("T0", "FT", "rod3d", "cage"), ("FT", "T7", "rod3d", "cage"), ("FT", "HU+", "rod3d", "cage"),
                                      ("FT", "HU-", "rod3d", "cage"))
    elif tok in ("t2d", "t2e", "t2u"):        # RC-T2 / RC-T5 (337 mm, the roof's spokes): 13.5 deep, 22.5 deep, a 6 x 4 tube
        sec = {"t2d": "rod3dL", "t2e": "rod3L", "t2u": "tube64t"}[tok]
        msec({"RC-T2": sec, "RC-T5": sec})
    elif tok == "t2m":                        # a node at RC-T2's middle (R2, R5), unbraced: the coordinator's list
        RC, T2 = _ring("RC", "T2")
        m = (RC + T2) / 2
        nod({"R2": tuple(float(x) for x in m), "R5": (float(m[0]), -float(m[1]), float(m[2]))})
        R["DROP"] = tuple(R["DROP"]) + ("RC-T2", "RC-T5")
        R["ADD"] = tuple(R["ADD"]) + (("RC", "R2", "rod3d", "cage"), ("R2", "T2", "rod3d", "cage"), ("RC", "R5", "rod3d", "cage"),
                                      ("R5", "T5", "rod3d", "cage"))
    elif tok in ("s0d", "s0e"):               # S0's own sockets to NA and B0 deeper (15 / 22.5; NA and B0 keep theirs: SOCK_AT)
        sec = {"s0d": "rod3", "s0e": "rod3L"}[tok]
        R["SOCK_AT"] = dict(R.get("SOCK_AT", {}), **{"S0:NA": sec, "S0:B0": sec, "S6:NA": sec, "S6:B6": sec})
    elif tok == "s0n":                        # full collars to the centre on S0 / S6 (no slim neck)
        R["NECK_AT"] = dict(R.get("NECK_AT", {}), S0=None, S6=None)
    elif tok[:2] == "pd" and tok[2:] in PD:        # the failing nodes (FAILING and twins) printed with that face down
        dn = PD[tok[2:]]
        pdw = {}
        for nd in FAILING:
            pdw[f"node {nd}"] = dn
            if TWIN.get(nd):
                pdw[f"node {TWIN[nd]}"] = (dn[0], -dn[1], dn[2])
        R["PRINT_DOWN"] = dict(R.get("PRINT_DOWN", {}), **pdw)
    elif tok == "cf":                               # the failing nodes (and twins) in PCTG-CF
        mats = {}
        for nd in FAILING:
            mats[nd] = "pctg_cf"
            if TWIN.get(nd):
                mats[TWIN[nd]] = "pctg_cf"
        R["NODE_MAT"] = dict(R.get("NODE_MAT", {}), **mats)
    elif tok.startswith("L_") and tok.count("_") == 2:   # that rod and its mirror 22.5 deep at both ends, wall 3 (rod3L)
        a, b = tok.split("_")[1:]
        ma, mb = TWIN.get(a, a), TWIN.get(b, b)
        msec({f"{a}-{b}": "rod3L", f"{ma}-{mb}": "rod3L"})
    elif tok.startswith("ring") and tok[4:].isdigit():   # an inner ring on the roof (nodes6 probe, 5 Dec): R0..R7 at pct % of each
        f = int(tok[4:]) / 100.0                          # spoke RC-Ti from RC, RC-Ti split there, the R nodes joined in a ring
        T = ["T0", "T1", "T2", "T3", "T4", "T5", "T6", "T7"]
        P = _ring("RC", *T)
        rc = P[0]
        nod({f"R{i}": tuple(float(x) for x in rc + f * (P[i + 1] - rc)) for i in range(8)})
        R["DROP"] = tuple(R["DROP"]) + tuple(f"RC-{t}" for t in T)
        R["ADD"] = tuple(R["ADD"]) + tuple(("RC", f"R{i}", "rod3", "cage") for i in range(8)) + \
            tuple((f"R{i}", T[i], "rod3", "cage") for i in range(8)) + tuple((f"R{i}", f"R{(i + 1) % 8}", "rod3", "cage") for i in range(8))
    elif tok.startswith("s_") and tok.count("_") == 3:   # one socket (and its twin): s_<node>_<other>_<d | dL | m | L> -> that node's
        nd, ot, k = tok.split("_")[1:]                    # socket on <other>'s rod 9 / 13.5 / 15 / 22.5 deep (SOCK_AT "<node>:<other>")
        sec = {"d": "rod3d", "dL": "rod3dL", "m": "rod3", "L": "rod3L"}[k]
        keys = {f"{nd}:{ot}": sec}
        if TWIN.get(nd, nd) != nd or TWIN.get(ot, ot) != ot:
            keys[f"{TWIN.get(nd, nd)}:{TWIN.get(ot, ot)}"] = sec
        R["SOCK_AT"] = dict(R.get("SOCK_AT", {}), **keys)
    elif tok.startswith("cf_") and tok.count("_") == 1:  # one node (and its twin) in PCTG-CF (nodes12: NA, S0 / S6)
        nd = tok[3:]
        R["NODE_MAT"] = dict(R.get("NODE_MAT", {}), **{nd: "pctg_cf"}, **({TWIN[nd]: "pctg_cf"} if TWIN.get(nd) else {}))
    elif tok.startswith("U_") and tok.count("_") == 2:   # that rod and its mirror a 6 x 4 tube (tube64t; nodes5, RC's spokes)
        a, b = tok.split("_")[1:]
        ma, mb = TWIN.get(a, a), TWIN.get(b, b)
        msec({f"{a}-{b}": "tube64t", f"{ma}-{mb}": "tube64t"})
    elif tok.startswith("p_") and tok.count("_") == 2 and tok.split("_")[2] in PD:   # one node (and its twin) printed that face down
        nd, dn = tok.split("_")[1], PD[tok.split("_")[2]]
        pdw = {f"node {nd}": dn}
        if TWIN.get(nd):
            pdw[f"node {TWIN[nd]}"] = (dn[0], -dn[1], dn[2])
        R["PRINT_DOWN"] = dict(R.get("PRINT_DOWN", {}), **pdw)
    elif tok[:2] in ("e_", "d_") and tok.count("_") == 1:   # every 3 mm socket of that node (and its twin) 22.5 / 15 deep, wall 3 /
        nd = tok[2:]                                        # 2.4, only where deeper (design.py SOCK_AT "node:*"); nodes3: S0's fix
        sec = "rod3L" if tok[0] == "e" else "rod3"
        keys = {f"{nd}:*": sec}
        if TWIN.get(nd):
            keys[f"{TWIN[nd]}:*"] = sec
        R["SOCK_AT"] = dict(R.get("SOCK_AT", {}), **keys)
    else:
        raise SystemExit(f"layout token? {tok}")


def patch(layout):
    """<letters>[.<fix>...]: letters B (the split), N (full collars on NA), x (a name); then fix tokens (_fix)"""
    from duet.overseer import v2 as V2
    R = V2.ROW29
    base, toks = layout.split(".")[0], layout.split(".")[1:]
    split = "B" in base
    if split and "S0" not in R["NOSE"]:      # the split is committed in v2.py since 5 Dec (Spark kept option B): then B is a name
        NA = np.asarray(V2.NA, float); B0 = np.asarray(V2.B0, float)
        S0 = tuple(float(x) for x in NA + 0.5 * (B0 - NA)); S6 = (S0[0], -S0[1], S0[2])
        R["NOSE"] = {"NA": V2.NA, "S0": S0, "S6": S6}
        R["NO_DOME"] = tuple(R["NO_DOME"]) + ("S0", "S6")
        add = [m for m in R["ADD"] if tuple(m[:2]) not in (("NA", "B0"), ("NA", "B6"))]
        add += [("NA", "S0", "rod3d", "cage"), ("S0", "B0", "rod3d", "cage"), ("S0", "T0", "rod3d", "cage"), ("S0", "B7", "rod3d", "cage"),
                ("NA", "S6", "rod3d", "cage"), ("S6", "B6", "rod3d", "cage"), ("S6", "T7", "rod3d", "cage"), ("S6", "B7", "rod3d", "cage")]
        R["ADD"] = tuple(add)
    if "N" in base:
        R["NECK_AT"] = dict(R.get("NECK_AT", {}), NA=None, **({"S0": None, "S6": None} if split else {}))
    bad = set(base) - set("BNx")
    if bad:
        raise SystemExit(f"layout letters? {sorted(bad)}")
    for t in toks:
        _fix(R, t)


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
