"""Landing print orientations (Spark 4 Dec, via the coordinator: "look for more fundfental structural gains" before the plain
1.5x sockets; the bumper research's node-and-retention.md A5 2: print so the landing sockets sit well in the layers, or split
the node). For each printed cage node and pod, the build direction (layer normal) that keeps its sockets' utilisation lowest
over the landing check's own cases (duet/tests/landing.py) under the frame model's print-layer rule (frame.py module doc): each
case is solved once and its member-end forces kept at every state up to its first failure; the layer rule only scales capacities, so a body's
sockets are re-rated for every candidate direction (4000 on a sphere) at those forces, and the direction with the least
worst utilisation over all cases wins (a left-right pair takes mirrored directions, scored together; a centre-line body takes one
in the mirror plane, 720 on that circle, so the drone stays mirror-symmetric between its layers too). The core and the head
keep theirs (their print is set by their size and faces). Then the landing check runs again with the new directions in the
frame's print_dirs (the truth: the forces at the new failure points differ). All F.

  python3 duet/tests/orient.py <frame> <assembly> --out <json>        (writes <json> and prints the landing summary before / after)
"""
import os, sys, json, math, argparse
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import numpy as np                                    # noqa: E402
import frame as F                                     # noqa: E402
import impact as IM                                   # noqa: E402
import landing_s as LD                                  # noqa: E402
import layers as LY                                   # noqa: E402


def fib(n=4000):
    k = np.arange(n) + 0.5; ph = np.arccos(1 - 2 * k / n); th = np.pi * (1 + 5 ** 0.5) * k
    return np.stack([np.sin(ph) * np.cos(th), np.sin(ph) * np.sin(th), np.cos(ph)], 1)


def capture(frame_path, asm_path, print_dirs=None):
    """the landing check's cases, each with its member-end forces at every state the solver visits up to its first failure
    (every state whose worst utilisation is still <= 1: a landing runs through stages, each loading its own sockets)"""
    data = json.load(open(frame_path))
    if print_dirs is not None:
        data["print_dirs"] = print_dirs
    M = F.Model(data, layers=True, assembly=asm_path)
    rec = {}

    def hook(model, st, lam, buckled, pcr_use, case):
        r = LD._utils_node_only(model, st, lam, buckled, pcr_use, case)
        key = case["name"]
        if r[0] <= 1.0 + 1e-6:                     # every state on the way (a landing runs through stages: feet touch, domes
            rec.setdefault(key, []).append((lam, (st["f0"] + lam * st["fF"]).copy(), r))   # plateau; each loads its own sockets)
        return r
    IM._utils_at = hook
    cases = [LD.case_for(M, d, nm) for nm, d in LD.landings()]
    lands = set(M.landing_nodes)
    cases += [dict(c, g=1.0) for c in F.build_cases(M, "full")
              if c["kind"] == "corner" and M.contact_nodes[c["touch"][0]] in lands and c["d"][2] <= -0.3]
    for c in cases:
        IM.run_case(M, c, v_ref=3.0)
    return M, data, rec


def optimise(M, rec, bodies, pairs):
    """{body: build direction} minimising the worst socket utilisation of the body's sockets over every captured case"""
    D = fib(); out, score = {}, {}
    ends = {}                                          # body -> [(member k, end e)]
    for k, m in enumerate(M.members):
        for e in range(2):
            if m["sock"][e] and M.layer_body[k][e] is not None:
                key = m["sock"][e].get("printed_body") or M.node_names[int(M.data["members"][k]["ij"[e]])]
                ends.setdefault(key, []).append((k, e))
    unit = lambda X: X / max(np.linalg.norm(X), 1e-30)   # noqa: E731
    per_case = []                                      # per case: raw utils and the load directions at every socket end
    for _, f, _ in [x for v in rec.values() for x in v]:
        N, Vi, Vj, Mi, Mj = F.end_checks(M, f)
        Vg, Mg = F.end_vectors(M, f)
        raw_p = np.maximum(0.0, N)[:, None] / M.v_cap_pull
        raw_s = np.stack([Vi, Vj], 1) / M.v_cap_side
        raw_m = np.stack([Mi, Mj], 1) / M.v_cap_mom
        kp, ks, km = F.layer_ks(M, f)
        per_case.append((raw_p, raw_s, raw_m, Vg, Mg, kp, ks, km))
    done = set()
    for b in bodies:
        if b in done or b not in ends:
            continue
        group = [b] + ([pairs[b]] if pairs.get(b) and pairs[b] != b and pairs[b] in ends else [])
        done.update(group)
        Dall = D
        if pairs.get(b) == b:                          # a centre-line body: its direction in the mirror plane (y = 0), so the
            t_ = np.linspace(0.0, 2 * np.pi, 720, endpoint=False)     # drone stays mirror-symmetric between its layers too (and
            D = np.stack([np.cos(t_), np.zeros_like(t_), np.sin(t_)], 1)   # topo_prep's centre parts print in that plane)
        worst = np.zeros(len(D)); worst_now = 0.0
        ew = {}                                        # per socket end: its own worst over the cases, at every direction
        for raw_p, raw_s, raw_m, Vg, Mg, kp0, ks0, km0 in per_case:
            for gi, g in enumerate(group):
                Dg = D if gi == 0 else D * np.array([1.0, -1.0, 1.0])
                for k, e in ends[g]:
                    worst_now = max(worst_now, raw_p[k, e] / kp0[k, e], raw_s[k, e] / ks0[k, e], raw_m[k, e] / km0[k, e])
                    a = M.layer_a[k, e]; r = M.layer_r[k, e]
                    v = unit(Vg[k, e]); h = np.cross(a, v); mh = unit(Mg[k, e]); w = np.cross(a, mh)
                    ca = np.abs(Dg @ a)
                    kp = F.layer_factor(ca, r)
                    ks = F.layer_factor(np.maximum(np.abs(Dg @ v), np.abs(Dg @ h)), r)
                    km = F.layer_factor(np.maximum(ca, np.maximum(np.abs(Dg @ mh), np.abs(Dg @ w))), r)
                    u = np.maximum(raw_p[k, e] / kp, np.maximum(raw_s[k, e] / ks, raw_m[k, e] / km))
                    worst = np.maximum(worst, u)
                    if gi == 0:
                        ew[(k, e)] = np.maximum(ew.get((k, e), 0.0), u)
        j = int(np.argmin(worst))
        for gi, g in enumerate(group):
            out[g] = (D[j] if gi == 0 else D[j] * np.array([1.0, -1.0, 1.0])).tolist()
            score[g] = dict(worst_util_before=round(float(worst_now), 3), worst_util_after=round(float(worst[j]), 3))
            if ew:                                     # the most a split node could give: each socket printed in its own best
                kb, eb = max(ew, key=lambda q: float(ew[q].min()))   # direction (a bound; the halves' joint not counted)
                score[g].update(split_bound=round(float(ew[(kb, eb)].min()), 3), split_limit=M.members[kb]["name"] + "_" + "ij"[eb])
        D = Dall
    return out, score


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("frame"); ap.add_argument("assembly"); ap.add_argument("--out")
    ap.add_argument("--bodies", default=None, help="comma list (default: every cage node and pod with sockets)")
    a = ap.parse_args()
    data = json.load(open(a.frame))
    pd0 = LY.print_dirs(a.assembly, data)
    M, data, rec = capture(a.frame, a.assembly, pd0)
    nn = data["node_names"]; X = np.asarray(data["nodes"], float)
    kinds = data.get("node_kinds") or [""] * len(nn)
    if a.bodies:
        bodies = a.bodies.split(",")
    else:
        bodies = [n for n, kd in zip(nn, kinds) if n in pd0 and (kd in ("cage", "pod") or n[0] == "P") and not n.startswith(("C", "H", "U"))]
    pairs = {}
    for i, n in enumerate(nn):
        j = int(np.argmin(np.linalg.norm(X - X[i] * [1, -1, 1], axis=1)))
        if np.linalg.norm(X[j] - X[i] * [1, -1, 1]) < 0.5:
            pairs[n] = nn[j]
    best, score = optimise(M, rec, bodies, pairs)
    pd1 = {k: dict(v) for k, v in pd0.items()}
    for b, d in best.items():
        pd1[b] = dict(pd1[b], build_dir=[round(float(x), 4) for x in d], down_normal=[round(-float(x), 4) for x in d], match="orient.py")
    data2 = json.load(open(a.frame)); data2["print_dirs"] = pd1
    tmp = (a.out or "orient") + ".frame.json"
    json.dump(data2, open(tmp, "w"))
    before = LD.run(a.frame, a.assembly, log=lambda *x: None)["summary"]
    after = LD.run(tmp, a.assembly, log=lambda *x: None)["summary"]
    os.remove(tmp)
    res = dict(before=before, after=after, print_down={b: [round(-float(x), 4) for x in d] for b, d in best.items()},
               build_dir_before={b: pd0[b]["build_dir"] for b in best}, score=score, tag="F")
    print("before", before); print("after ", after)
    if a.out:
        json.dump(res, open(a.out, "w"), indent=1)


if __name__ == "__main__":
    main()
