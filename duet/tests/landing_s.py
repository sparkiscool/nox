"""(The Scout worker's port, kept as landing_s.py beside the Overseer's landing.py when the two met on 4 Dec; the page and the
report use landing.py for both drones.) Hard landings (Spark 4 Dec: "all of the damage has come from hard landings"): the first node to crack in a flat drop, eight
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


# ground_stops / ground_supports: duet/bumpers/v2land.py 523089a0, copied unchanged
TOUCH_TIE = math.radians(0.5)   # points meeting the ground within this much turn of the first count as meeting it together (E)
COLLINEAR = 0.10                 # a foot nearer the line through its two stops than this share of their span: a line, no stop (E)


def _touch_angles(N, P, w, d, skip):
    """{contact index: the turn (rad) about the axis w through P at which it meets the ground plane (through P, normal d: the
    fall direction)}; points in `skip` are left out"""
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


def ground_stops(N, ci, d, cg, pose=False):
    """the two spin stops of a one-node landing, from geometry (coordinator, 4 Dec): the drone turns about the first foot the way
    its CG keeps falling until a second point meets the ground, then about the line through the two until a third does; those
    two points, chosen from every contact node, domed or bare. Points that meet the ground together (a flat bottom landing
    flat) give the pair that spans the widest triangle with the foot. Three points in a line (within COLLINEAR of their span:
    the nose foot between the two front feet) stop no turn: the drone goes on about that line, the way its CG falls, until a
    point off it meets the ground. pose: also the drone's turn (a rotation matrix, drone axes) from the fall to resting on the
    three"""
    P = N[ci]
    area = lambda Q, a, b: float(np.linalg.norm(np.cross(Q[a] - P, Q[b] - P)))

    def falls(u, Q, c_, o):                                   # the axis u through o, turned the way the CG falls
        return -u if (np.cross(u, c_ - Q[o]) @ d) < 0 else u

    w = np.cross(cg - P, d); w /= np.linalg.norm(w)           # the CG keeps moving along d
    th = _touch_angles(N, P, w, d, {ci}); th1 = min(th.values())
    S1 = [j for j, t in th.items() if t <= th1 + TOUCH_TIE]
    R = _rot(w, th1)
    if len(S1) >= 2:
        pair = list(max(((a, b) for a in S1 for b in S1 if a < b), key=lambda ab: area(N, *ab)))
    else:
        j1 = S1[0]
        N2 = P + (N - P) @ R.T; c2 = P + R @ (cg - P)
        u = N2[j1] - P; u /= np.linalg.norm(u); u = falls(u, N2, c2, ci)   # turn about the foot-to-stop line
        th = _touch_angles(N2, P, u, d, {ci, j1}); th2 = min(th.values())
        S2 = [j for j, t in th.items() if t <= th2 + TOUCH_TIE]
        pair = [j1, max(S2, key=lambda b: area(N2, j1, b))]
        R = _rot(u, th2) @ R
    N3 = P + (N - P) @ R.T; c3 = P + R @ (cg - P)
    x, y = max(((ci, pair[0]), (ci, pair[1]), (pair[0], pair[1])), key=lambda e: float(np.linalg.norm(N3[e[1]] - N3[e[0]])))
    span = float(np.linalg.norm(N3[y] - N3[x]))
    if area(N3, *pair) / span < COLLINEAR * span:             # (the parallelogram over the longest side: the triangle's height)
        u = N3[y] - N3[x]; u /= np.linalg.norm(u); u = falls(u, N3, c3, x)
        th = _touch_angles(N3, N3[x], u, d, {ci, *pair}); th3 = min(th.values())
        S3 = [j for j, t in th.items() if t <= th3 + TOUCH_TIE]
        pair = list(max(((a, b) for a in pair for b in S3), key=lambda ab: area(N3, *ab)))
        R = _rot(u, th3) @ R
    return (pair, R) if pose else pair


def ground_supports(N, ci, far, d, R):
    """the one-foot landing's supports once it rests on three points: the foot held in 3 directions, each stop pushed along the
    ground's normal as the drone lies then (drone axes, R.T d), one stop held across its lever in the ground plane (the yaw). The
    corner-hit supports (frame.single_supports) hold the stops across the fall instead: with a mirrored pair of stops (the nose
    foot's two front feet) they leave the tip-over moment almost unheld and one stop pulling on the ground"""
    e = np.cross(d, [0, 0, 1.0]) if abs(d[2]) < 0.9 else np.cross(d, [1.0, 0, 0]); e /= np.linalg.norm(e); f = np.cross(d, e)
    dn = R.T @ np.asarray(d, float); dn /= np.linalg.norm(dn)
    t = np.cross(dn, N[far[0]] - N[ci]); t /= np.linalg.norm(t)
    return [(ci, np.asarray(d, float)), (ci, e), (ci, f), (far[0], dn), (far[1], dn), (far[0], t)]


def one_foot(M, tilt=FOOT_TILT):
    """one foot first (ported from duet/bumpers/v2land.py one_foot, b33db1ce, 4 Dec): the drone falls tilted `tilt` toward each
    landing node, held at that node alone with two nodes stopping the spin (frame.py's corner-hit supports): the next two to meet
    the ground as it turns about the foot (ground_stops; was the two farthest from the line of fall), each pushed along
    the ground's normal as the drone then lies (ground_supports, 523089a0). Where another node stands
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
        far, R = ground_stops(N, cj, d, cg, pose=True)
        nm = f"one foot {M.node_names[M.contact_nodes[cj]]} tilt {tilt:.0f}" + ("" if cj == ci else f" (falling toward {M.node_names[i]})")
        out.append(dict(kind="corner", name=nm, d=d, n=d, g=1.0, touch=[cj], single=far,
                        supports=ground_supports(N, cj, far, d, R)))   # each stop pushed along the ground's normal (523089a0)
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
    ap.add_argument("--model", choices=("v1", "v2"), default="v1",
                    help="v1 (default): today's QS check; v2: duet/LANDING_MODEL.md's pick (QS screen on the v2 capacities, "
                         "then the dynamic solve on the governing cases)")
    ap.add_argument("--qs-only", action="store_true", help="with --model v2: the QS screen alone")
    a = ap.parse_args()
    if a.model == "v2":
        import landing_model as LM
        M = F.Model(json.load(open(a.frame)), layers=True, assembly=a.assembly)
        r = LM.run_v2(M, dyn=not a.qs_only, caps_kw=dict(rods="buckled") if a.rods else None)
        r.update(frame=a.frame)
        print(f"worst {r['summary']['worst_cm']} cm ({r['summary']['worst_case']}; {r['summary']['worst_fail']}), "
              f"QS screen {r['summary']['qs_screen_worst_cm']} ({r['summary']['model']}, F)")
    else:
        r = run(a.frame, a.assembly, rods=a.rods)
    if a.out:
        json.dump(r, open(a.out, "w"), indent=1, default=float)
