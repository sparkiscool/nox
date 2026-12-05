"""Hard landings on the v2 domes and feet: the bumper research's sim/landing.py and nodeonly.py ported onto this repo's frame
models (duet/tests/frame.py, impact.py) with the v2 laws (v2.py) and every node's face height (interface.json).

Cases (research method, E): flat, eight 20 deg tilts, every one-foot corner landing; drop heights 0.3 / 0.5 / 1.0 / 1.5 m on
the flat case (peak foot force, the foot's travel against its stroke, deceleration, broken or not). First failure counts a
NODE (printed member, socket, spring capacity): the carbon rods count as surviving, as in Spark's crashes (research
nodeonly.py). Sockets on every member 1.5 x deep (the research pick; landing path only gave the same numbers there).
Face height: the Scout worker's z_f (their message, 4 Dec); the Overseer's lowest_if_sockets_move (DEFAULT until its worker
reports). The dome's crown sits at z_f + H on the node's axis.

python3 duet/bumpers/v2land.py <drone> <T spec json> <B spec json> [out.json]
"""
import copy, json, math, os, sys
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ[_v] = "1"
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "duet", "tests"))
import numpy as np  # noqa: E402

from duet.bumpers import drones as DR, v2 as V  # noqa: E402
import frame as FR, impact as IM  # noqa: E402

G0 = 9.81
DROPS = (0.3, 0.5, 1.0, 1.5)
SOCK = 1.5


def _utils_node_only(model, st, lam, buckled, pcr_use, case):
    """research nodeonly.py: carbon members never fail (stress, Euler); printed members, sockets, springs as before"""
    f = st["f0"] + lam * st["fF"]
    U = FR.member_utils(model, f)
    carbon = np.array(["carbon" in m["material"] for m in model.members])
    best = (0.0, "", "")
    for q, nm in enumerate(FR.UTIL_NAMES):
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
            dl = FR.spring_local(s, d)
            fm = float(np.linalg.norm([s["laws"][a].force(dl[a]) for a in range(len(s["laws"]))]))
            if fm / s["cap"] > best[0]:
                best = (fm / s["cap"], "spring capacity", s["name"])
    return best


IM._utils_at = _utils_node_only


def zf_table(drone):
    J = json.load(open(os.path.join(HERE, "interface.json")))
    if drone == "scout":
        ch = J["scout"]["chosen_by_scout_worker"]
        return {n: float(ch[n]) for n in ch if n[0] in "TB"}
    return {r["node"]: float(r["lowest_if_sockets_move"]["z_f"]) for r in J["overseer"]["nodes"]}


def model(D, sT, sB, sock=SOCK):
    """sT, sB None: today's domes (the build's laws, masses and crowns: S0)"""
    zf = zf_table(D["name"])
    laws, masses, reach = {}, {}, {}
    for n, nd in (D["nodes"].items() if sB is not None else ()):
        s = sB if n.startswith("B") else sT
        laws[n] = V.law(s)
        masses[n] = round(V.part_mass(s), 3)
        reach[n] = nd["axis"] * (zf[n] + V.top(s) - 0.2)
    F = DR.frame_with(D, laws, masses, reach)
    F = copy.deepcopy(F)
    for m in F["members"]:
        for k in ("socket_i", "socket_j"):
            if m.get(k):
                m[k]["depth_mm"] = m[k]["depth_mm"] * sock
    return FR.Model(F, layers=True, assembly=D["asm"])


def _case(M, d, name):
    d = np.asarray(d, float); d /= np.linalg.norm(d)
    touch, nrm = FR.contact(M.contact_X, d, M.cg)
    return dict(kind="crash", name=name + " on " + "-".join(M.node_names[M.contact_nodes[i]] for i in touch), d=d, n=nrm,
                g=1.0, touch=touch)


def landings():
    out = [("flat", [0, 0, -1])]
    t = math.radians(20)
    for a in range(0, 360, 45):
        out.append((f"tilt20 az{a}", [math.sin(t) * math.cos(math.radians(a)), math.sin(t) * math.sin(math.radians(a)), -math.cos(t)]))
    return out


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


def one_foot(M, tilt=30.0):
    """one foot first: the drone falls tilted 30 deg (DEFAULT) toward each bottom node, held at that node with two nodes
    stopping it: the next two to meet the ground as it turns about the foot (ground_stops), each pushed along the ground's
    normal as it then lies (ground_supports); the research's one-node corner landings, which the hull-corner cases miss on the
    Overseer"""
    N = M.contact_X; cg = M.cg; out = []
    t = math.radians(tilt)
    for i in M.landing_nodes:
        ci = M.contact_nodes.index(i)
        h = N[ci] - cg; h[2] = 0.0; h /= np.linalg.norm(h)
        d = math.sin(t) * h + np.array([0.0, 0.0, -math.cos(t)])
        assert int(np.argmax(N @ d)) == ci
        far, R = ground_stops(N, ci, d, cg, pose=True)
        out.append(dict(kind="corner", name=f"one foot {M.node_names[i]} tilt {tilt:.0f}", d=d, n=d, g=1.0, touch=[ci], single=far,
                        supports=ground_supports(N, ci, far, d, R)))
    return out


def _row(M, c, r):
    v = r["v_survive_mps"]; ff = r["first_failure"] or {}
    return dict(case=c["name"], v=v, h_cm=round(100 * v * v / (2 * G0), 1), fail=ff.get("check"), where=(ff.get("where") or "")[:80],
                g_fail=r.get("lambda_fail_g"), touch=r["touch"])


def run(drone, sT, sB, drops=True, corners=True, sock=SOCK):
    D = DR.load(drone)
    M = model(D, sT, sB, sock)
    res = dict(drone=drone, T=sT, B=sB, mass_model_g=round(float(M.total_mass), 1), cases=[], drops={})
    strokeB = V.stroke(sB) if sB is not None else float("nan")
    for nm, d in landings():
        c = _case(M, d, nm); r = IM.run_case(M, c, v_ref=3.0)
        res["cases"].append(_row(M, c, r))
        if nm == "flat" and drops:
            for h in DROPS:
                rr = IM.run_case(M, c, v_ref=math.sqrt(2 * G0 * h)); a = rr["at_v_ref"]
                feet = [s for s in a.get("springs", []) if s["role"] == "bumper"]
                fb = max(feet, key=lambda s: s["force_N"]) if feet else {}
                res["drops"][str(h)] = dict(decel_g=a.get("decel_g"), foot_N=a.get("peak_node_force_N"),
                                            foot_travel_mm=round(fb.get("axial_mm", float("nan")), 2) if fb else None,
                                            stroke_used=round(abs(fb.get("axial_mm", 0.0)) / strokeB, 2) if fb else None,
                                            member_N=a.get("peak_member_force_N"), member=a.get("peak_member"),
                                            broken=a.get("failed_before"))
    if corners:
        for c in one_foot(M):
            r = IM.run_case(M, c, v_ref=3.0)
            res["cases"].append(dict(_row(M, c, r), one_foot=True))
    hs = [c["h_cm"] for c in res["cases"]]
    res["worst_cm"] = min(hs)
    res["worst_case"] = min(res["cases"], key=lambda c: c["h_cm"])
    res["flat_cm"] = res["cases"][0]["h_cm"]
    res["tilt_min_cm"] = min(c["h_cm"] for c in res["cases"][1:9])
    one = [c["h_cm"] for c in res["cases"] if c.get("one_foot")]
    res["one_foot_min_cm"] = min(one) if one else None
    return res


def crashes(drone, sT, sB, sock=SOCK):
    """T4 (tests/impact.py): the 14 crash directions and the corner hits on the same model (the top domes' case), node-only"""
    D = DR.load(drone)
    M = model(D, sT, sB, sock)
    r = IM.t4(M, corners=True)
    dirs = {tuple(np.round(x["dir"], 2)): x for x in r["directions"]}
    top = dirs.get((0.0, 0.0, 1.0))
    h = lambda v: round(100 * v * v / (2 * G0), 1)
    w = r["v_survive_min_mps"]
    cor = r.get("corners", {}).get("v_survive_min_mps")
    return dict(worst_cm=h(w["value"]), worst_case=w.get("case"), worst_fail=(w.get("failure") or {}).get("where"),
                mean_cm=h(r["v_survive_mean_mps"]), top_cm=h(top["v_survive_mps"]) if top else None,
                corner_cm=h(cor) if cor else None, corner_case=r.get("corners", {}).get("case"),
                corner_fail=((r.get("corners", {}).get("failure") or {}).get("where") or "")[:60],
                dirs=[(np.round(x["dir"], 2).tolist(), h(x["v_survive_mps"]), (x["first_failure"] or {}).get("where", "")[:40])
                      for x in r["directions"]])


if __name__ == "__main__":
    drone = sys.argv[1]
    sT = json.loads(sys.argv[2]); sB = json.loads(sys.argv[3])
    sT = V.spec(drone, **sT) if sT else None; sB = V.spec(drone, **sB) if sB else None
    r = run(drone, sT, sB)
    out = sys.argv[4] if len(sys.argv) > 4 else None
    if out:
        json.dump(r, open(out, "w"), indent=1, default=float)
    print(drone, "worst", r["worst_cm"], "flat", r["flat_cm"], "tilt", r["tilt_min_cm"], "one foot", r["one_foot_min_cm"],
          "|", r["worst_case"]["case"][:50], r["worst_case"]["fail"], r["worst_case"]["where"][:40])
    for h, a in r["drops"].items():
        print("  drop", h, a)
