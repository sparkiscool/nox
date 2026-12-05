"""Hard landings on a built frame (Spark 4 Dec: "all of the damage has come from hard landings"): the drop height at which the
first printed part gives, on ONE model and case set, the bumper check's (duet/bumpers/v2land.py at 6e054701, the coordinator's
reporting rule, 4 Dec):

  cases      flat, eight 20 deg tilts, every one-node corner landing on a foot (frame.py's corner hits at a landing node with
             d_z < -0.3, the research's sim/landing.py) and one foot first at 30 deg toward each foot (v2land.one_foot; its
             two spin stops the next contact nodes to meet the ground as the drone turns about the foot, de83aef6)
  failure    node-only (v2land._utils_node_only, the research's nodeonly.py): the first printed member, socket or strap (spring
             capacity) to fail; carbon rods never fail (stress, Euler); no clearance check
  sockets    as built (the V2 build's landing path is 1.5 x deep); --sock k multiplies every socket's depth (1.5 = v2land's rule,
             used for a frame built without the landing path's 1.5 x, today's V1)

Every number is F (frame model, quasi-static, single event: no fatigue, no damping); the springs (feet, domes, the pack strap)
as the frame json has them, the print orientations from the assembly's meshes.

    python3 duet/tests/landing.py <frame.json> <assembly.json> [--sock 1.0] [--out results.json]

--model v2 [--qs-only] runs the model picked in duet/LANDING_MODEL.md (REDO item 1, 4 Dec) instead: the same cases screened
on the v2 capacities (glue 6 MPa, impact rate 1.2), then a dynamic solve with damping on the governing cases
(duet/tests/landing_model.py run_v2). The default stays v1 until Spark switches it.
"""
import os
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")
import sys, json, math, copy, argparse
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.dirname(os.path.dirname(HERE)))
import frame as FR                       # noqa: E402
import impact as IM                      # noqa: E402
from duet.bumpers import v2land as VL    # noqa: E402  (sets impact's checks to node-only)

G = 9.81
TILT_ONE = 30.0                          # v2land.one_foot's DEFAULT


def h_cm(v):
    return round(100.0 * v * v / (2 * G), 1)


def model(frame, assembly, sock=1.0):
    F = json.load(open(frame)) if isinstance(frame, str) else frame
    if sock != 1.0:
        F = copy.deepcopy(F)
        for m in F["members"]:
            for k in ("socket_i", "socket_j"):
                if m.get(k):
                    m[k]["depth_mm"] = m[k]["depth_mm"] * sock
    return FR.Model(F, layers=True, assembly=assembly)


def corners(M):
    """the research's one-node corner landings: frame.py's corner hits (load through the node and the CG) at a landing node,
    falling at least 17.5 deg below level (d_z < -0.3)"""
    lands = set(M.landing_nodes); out = []
    for c in FR.build_cases(M, "full"):
        if c["kind"] != "corner" or M.contact_nodes[c["touch"][0]] not in lands or c["d"][2] > -0.3:
            continue
        out.append(dict(c, g=1.0))
    return out


def _row(M, c, r, kind):
    v = r["v_survive_mps"]; ff = r["first_failure"] or {}
    return dict(case=c["name"], kind=kind, v=round(float(v), 3), h_cm=h_cm(v), fail=ff.get("check"), where=(ff.get("where") or "")[:90],
                g_fail=r.get("lambda_fail_g"), touch=r["touch"])


def run(M, drops=VL.DROPS):
    res = dict(mass_g=round(float(M.total_mass), 1), layers=M.layer_note, model="v2land node-only", cases=[], drops={})
    for nm, d in VL.landings():
        c = VL._case(M, d, nm); r = IM.run_case(M, c, v_ref=3.0)
        res["cases"].append(_row(M, c, r, "flat" if nm == "flat" else "tilt20"))
        if nm == "flat":
            for h in drops:
                a = IM.run_case(M, c, v_ref=math.sqrt(2 * G * h))["at_v_ref"]
                feet = [s for s in a.get("springs", []) if s["role"] == "bumper"]
                fb = max(feet, key=lambda s: s["force_N"]) if feet else {}
                res["drops"][str(h)] = dict(decel_g=a.get("decel_g"), foot_N=a.get("peak_node_force_N"),
                                            foot_travel_mm=round(abs(fb.get("axial_mm", float("nan"))), 2) if fb else None,
                                            member_N=a.get("peak_member_force_N"), member=a.get("peak_member"), broken=a.get("failed_before"))
    for c in corners(M):
        res["cases"].append(_row(M, c, IM.run_case(M, c, v_ref=3.0), "corner"))
    for c in VL.one_foot(M, TILT_ONE):
        res["cases"].append(dict(_row(M, c, IM.run_case(M, c, v_ref=3.0), "one foot 30"),
                                 stops=[M.node_names[M.contact_nodes[j]] for j in c["single"]]))
    cs = res["cases"]; worst = min(cs, key=lambda c: c["h_cm"])
    mn = lambda k: min((c["h_cm"] for c in cs if c["kind"] == k), default=None)
    res["summary"] = dict(worst_cm=worst["h_cm"], worst_case=worst["case"], worst_fail=f"{worst['fail']}: {worst['where']}",
                          flat_cm=mn("flat"), tilt20_min_cm=mn("tilt20"), corner_min_cm=mn("corner"), one_foot30_min_cm=mn("one foot 30"),
                          tag="F")
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("frame"); ap.add_argument("assembly")
    ap.add_argument("--sock", type=float, default=1.0); ap.add_argument("--out")
    ap.add_argument("--model", choices=("v1", "v2"), default="v1",
                    help="v1 (default): today's QS node-only check; v2: duet/LANDING_MODEL.md's pick (QS screen on the v2 "
                         "capacities, then the dynamic solve on the governing cases; about 10 to 30 min a drone)")
    ap.add_argument("--qs-only", action="store_true", help="with --model v2: the QS screen alone (about 1 min)")
    a = ap.parse_args()
    if a.model == "v2":
        import landing_model as LM
        r = LM.run_v2(model(a.frame, a.assembly, a.sock), dyn=not a.qs_only)
        r.update(frame=a.frame, sock=a.sock)
        if a.out:
            json.dump(r, open(a.out, "w"), indent=1, default=float)
        s = r["summary"]
        print(f"landing ({s['model']}, F, sockets x{a.sock}): worst {s['worst_cm']} cm ({s['worst_case']}; {s['worst_fail']}), "
              f"flat {s['flat_cm']}, tilt20 min {s['tilt20_min_cm']}, corner min {s['corner_min_cm']}, one foot 30 min "
              f"{s['one_foot30_min_cm']}; QS screen {s['qs_screen_worst_cm']}; mass {r['mass_g']} g")
        return
    r = run(model(a.frame, a.assembly, a.sock))
    r.update(frame=a.frame, sock=a.sock)
    if a.out:
        json.dump(r, open(a.out, "w"), indent=1, default=float)
    s = r["summary"]
    print(f"landing (F, node-only, sockets x{a.sock}): worst {s['worst_cm']} cm ({s['worst_case']}; {s['worst_fail']}), flat {s['flat_cm']}, "
          f"tilt20 min {s['tilt20_min_cm']}, corner min {s['corner_min_cm']}, one foot 30 min {s['one_foot30_min_cm']}; mass {r['mass_g']} g")
    for c in r["cases"]:
        print(f"  {c['h_cm']:6.1f} cm  {c['kind']:11s} {c['fail']}: {c['where'][:50]}  | {c['case'][:70]} {c.get('stops', '')}")
    for h, d in r["drops"].items():
        print("  flat drop", h, "m:", d)


if __name__ == "__main__":
    main()
