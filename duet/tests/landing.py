"""Hard landings (Spark 4 Dec: "all of the damage has come from hard landings"): the first node to crack in a flat drop, eight
20 deg tilts, every one-node corner landing on a landing node and one foot first at 30 deg (the bumper check's case, duet/bumpers/
v2land.py one_foot, 4 Dec: it governed the V2 Scout there), as a drop height (cm, F). Rods and tubes count as surviving
(his crashes: the rods survive, the nodes crack); printed members, sockets and springs are checked. Ported from the bumper
research's sim/landing.py and sim/nodeonly.py (project folder duet/bumper-research, 4 Dec) and run on the build's own frame
model, with its own dome laws (the research put the S2 rule on every node). --rods counts a rod's stress and buckling too.

  python3 duet/tests/landing.py duet/scout/scout_duet.frame.json duet/scout/scout_duet.assembly.json --out duet/results/scout_landing.json
"""
import os, sys, json, math, argparse
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import numpy as np                                    # noqa: E402
import frame as F                                     # noqa: E402
import impact as IM                                   # noqa: E402
G = 9.81
TILT = 20.0                                           # deg, the research's tilt set (eight azimuths, 45 apart)
FOOT_TILT = 30.0                                      # deg, one foot first (duet/bumpers/v2land.py one_foot, DEFAULT there)


def _utils_node_only(model, st, lam, buckled, pcr_use, case):
    """impact._utils_at less the carbon: no Euler row, no stress row on a carbon member, no buckled-rod row (the research's
    node-only rule, sim/nodeonly.py; prop clearance is not a crack and is left out, as there)"""
    f = st["f0"] + lam * st["fF"]
    U = F.member_utils(model, f)
    carbon = np.array(["carbon" in str(m.get("material", "")) for m in model.members])
    best = (0.0, "", "")
    for q, nm in enumerate(F.UTIL_NAMES):
        if nm == "euler":
            continue
        col = U[:, q].copy()
        if nm == "stress":
            col[carbon] = 0.0
        k = int(np.argmax(col))
        if col[k] > best[0]:
            best = (float(col[k]), nm, model.members[k]["name"])
    for s, d in zip(model.springs, st["s0"] + lam * st["sF"]):
        if s["cap"]:
            dl = F.spring_local(s, d)
            fm = float(np.linalg.norm([s["laws"][a].force(dl[a]) for a in range(len(s["laws"]))]))
            if fm / s["cap"] > best[0]:
                best = (fm / s["cap"], "spring capacity", s["name"])
    return best


def landings():
    out = [("flat", [0.0, 0.0, -1.0])]
    t = math.radians(TILT)
    for a in range(0, 360, 45):
        out.append((f"tilt20 az{a}", [math.sin(t) * math.cos(math.radians(a)), math.sin(t) * math.sin(math.radians(a)), -math.cos(t)]))
    return out


TOUCH_TIE = math.radians(0.5)   # points meeting the ground within this much turn of the first count as meeting it together (E)


def _touch_angles(N, P, w, d, skip):
    """{contact index: the turn (rad) about the axis w through P at which it meets the ground plane (through P, normal d: the
    fall direction)}; points in `skip` are left out (duet/bumpers/v2land.py b33db1ce)"""
    out = {}
    for j in range(len(N)):
        if j in skip:
            continue
        r = N[j] - P; rp = r - (r @ w) * w
        B, C = float(d @ rp), float(d @ np.cross(w, rp))        # height along d after turning th: B cos th + C sin th
        out[j] = 0.0 if B > -1e-6 else math.atan2(-B, C)
    return out


def _rot(w, th):
    K = np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])
    return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K


def ground_stops(N, ci, d, cg):
    """the two spin stops of a one-node landing, from geometry (the coordinator, 4 Dec; duet/bumpers/v2land.py b33db1ce): the
    drone turns about the first foot the way its CG keeps falling until a second point meets the ground, then about the line
    through the two until a third does; those two points, chosen from every contact node, domed or bare. Points that meet the
    ground together (within TOUCH_TIE) give the pair that spans the widest triangle with the foot"""
    P = N[ci]
    area = lambda Q, a, b: float(np.linalg.norm(np.cross(Q[a] - P, Q[b] - P)))     # noqa: E731
    w = np.cross(cg - P, d); w /= np.linalg.norm(w)           # the CG keeps moving along d
    th = _touch_angles(N, P, w, d, {ci}); th1 = min(th.values())
    S1 = [j for j, t in th.items() if t <= th1 + TOUCH_TIE]
    if len(S1) >= 2:
        return list(max(((a, b) for a in S1 for b in S1 if a < b), key=lambda ab: area(N, *ab)))
    j1 = S1[0]
    R = _rot(w, th1); N2 = P + (N - P) @ R.T; c2 = P + R @ (cg - P)
    u = N2[j1] - P; u /= np.linalg.norm(u)
    if (np.cross(u, c2 - P) @ d) < 0:                         # turn about the foot-to-stop line the way the CG falls
        u = -u
    th = _touch_angles(N2, P, u, d, {ci, j1}); th2 = min(th.values())
    S2 = [j for j, t in th.items() if t <= th2 + TOUCH_TIE]
    return [j1, max(S2, key=lambda b: area(N2, j1, b))]


def one_foot(M, tilt=FOOT_TILT):
    """one foot first (ported from duet/bumpers/v2land.py one_foot, b33db1ce, 4 Dec): the drone falls tilted `tilt` toward each
    landing node, held at that node alone with two nodes stopping the spin (frame.py's corner-hit supports): the next two to meet
    the ground as it turns about the foot (ground_stops; was the two farthest from the line of fall). Where another node stands
    further out along that line, it is the one that lands (named so, the case kept once)"""
    N = M.contact_X; cg = M.cg; out, seen = [], set()
    t = math.radians(tilt)
    for i in M.landing_nodes:
        ci = M.contact_nodes.index(i)
        h = N[ci] - cg; h[2] = 0.0; h /= np.linalg.norm(h)
        d = math.sin(t) * h + np.array([0.0, 0.0, -math.cos(t)])
        cj = int(np.argmax(N @ d))
        if cj in seen:
            continue
        seen.add(cj)
        far = ground_stops(N, cj, d, cg)
        nm = f"one foot {M.node_names[M.contact_nodes[cj]]} tilt {tilt:.0f}" + ("" if cj == ci else f" (falling toward {M.node_names[i]})")
        out.append(dict(kind="corner", name=nm, d=d, n=d, g=1.0, touch=[cj], single=far))
    return out


def case_for(model, d, name):
    d = np.asarray(d, float); d /= np.linalg.norm(d)
    touch, nrm = F.contact(model.contact_X, d, model.cg)
    return dict(kind="crash", name=name + " on " + "-".join(model.node_names[model.contact_nodes[i]] for i in touch), d=d, n=nrm,
                g=1.0, touch=touch)


def row(r, c, **kw):
    v = r["v_survive_mps"]; ff = r["first_failure"] or {}
    return dict(case=c["name"], v=v, h_cm=round(100 * v * v / (2 * G), 1), fail=ff.get("check"), where=ff.get("where"),
                g_fail=r.get("lambda_fail_g"), touch=r["touch"], top_sockets=r.get("top_sockets_at_failure"), **kw)


def run(frame_path, asm_path, rods=False, heights=(0.5, 1.0), log=print):
    if not rods:
        IM._utils_at = _utils_node_only
    data = json.load(open(frame_path))
    M = F.Model(data, layers=True, assembly=asm_path)
    res = dict(frame=frame_path, mode="rods and nodes" if rods else "node-only (rods survive)", mass_g=round(M.total_mass, 1),
               layers=M.layers_on, cases=[])
    for nm, d in landings():
        c = case_for(M, d, nm)
        r = IM.run_case(M, c, v_ref=3.0)
        rr = row(r, c, kind="flat" if nm == "flat" else "tilt")
        if nm == "flat":
            rr["at_h"] = {}
            for h in heights:
                a = IM.run_case(M, c, v_ref=math.sqrt(2 * G * h))["at_v_ref"]
                rr["at_h"][str(h)] = dict(decel_g=a.get("decel_g"), foot_N=a.get("peak_node_force_N"), member_N=a.get("peak_member_force_N"),
                                          member=a.get("peak_member"), broken=a.get("failed_before"))
        res["cases"].append(rr)
    lands = set(M.landing_nodes)
    for c in F.build_cases(M, "full"):
        if c["kind"] != "corner" or M.contact_nodes[c["touch"][0]] not in lands or c["d"][2] > -0.3:
            continue
        c = dict(c, g=1.0)
        res["cases"].append(row(IM.run_case(M, c, v_ref=3.0), c, kind="one node"))
    for c in one_foot(M):
        res["cases"].append(row(IM.run_case(M, c, v_ref=3.0), c, kind="one foot"))
    hs = lambda k: [x["h_cm"] for x in res["cases"] if x["kind"] == k]   # noqa: E731
    w = min(res["cases"], key=lambda x: x["h_cm"])
    res["summary"] = dict(worst_cm=w["h_cm"], worst_case=w["case"], worst_fail=f"{w['fail']} {w['where']}",
                          flat_cm=hs("flat")[0], tilt_min_cm=min(hs("tilt")), one_node_min_cm=min(hs("one node") or [None]),
                          one_foot_min_cm=min(hs("one foot") or [None]), tag="F")
    for x in res["cases"]:
        log(f"  {x['v']:5.2f} m/s {x['h_cm']:6.1f} cm  {x['fail']}: {x['where']}  | {x['case'][:70]}")
        for h, a in x.get("at_h", {}).items():
            log(f"      drop {h} m: decel {a['decel_g']} g, peak foot {a['foot_N']} N, member {a['member_N']} N {a['member']}")
    log(f"worst {res['summary']['worst_cm']} cm ({res['summary']['worst_fail']}), flat {res['summary']['flat_cm']}, "
        f"tilt min {res['summary']['tilt_min_cm']}, one node min {res['summary']['one_node_min_cm']}, "
        f"one foot 30 min {res['summary']['one_foot_min_cm']} (F)")
    return res


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("frame"); ap.add_argument("assembly")
    ap.add_argument("--out", default=None)
    ap.add_argument("--rods", action="store_true", help="count the rods' stress and buckling too")
    a = ap.parse_args()
    r = run(a.frame, a.assembly, rods=a.rods)
    if a.out:
        json.dump(r, open(a.out, "w"), indent=1, default=float)
