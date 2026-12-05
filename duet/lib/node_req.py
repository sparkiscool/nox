"""The node requirement (the coordinator, 5 Dec, from Spark 4 Dec 8:58 PM: "i just want you to make this drone topology generated
and actually pasws the strength we need it to be to function properly and not break apartt"). A node is taken only when it passes
outright; "no weaker than drawn" is dropped. The cases (DEFAULT, the coordinator's, the same for every part):

  landing  a 30 cm drop (2.43 m/s) at tilt 0, 15 and 30 deg, azimuth every 45 deg (17 cases), the forces taken at 30 cm: the
           landing model's state when the drone's kinetic energy at 2.43 m/s is stored (impact.run_case v_ref, keep_ref), not
           at its first failure. Flat: the landing nodes together (v2land._case); tilted: the first foot along the fall, then
           the drone turned about it until two more points meet the ground (v2land.ground_stops / ground_supports, one_foot's
           construction at any azimuth). The node's worst as-built index <= 0.5.
  hit      the cage into a wall at 1.5 m/s along the 6 face directions (+-x, +-y, +-z; the contact face the CG ray leaves
           through, v2land._case), forces at 1.5 m/s: <= 1.0.
  handling 50 N on the node (topo/handling.py HAND_N, MIL-STD-1472 thumb push, E) along +-x, +-y, +-z, the drone held at its
           core (its rigid body's master node) in all six; the frame model (frame.py, T3's) carries it to the node's sockets, and the
           node's support (its face, or its most loaded socket) takes the hand's push: <= 1.0.
  no 35 g corner hits, and none of frame.py's T3 set (35 g crash, 6 g landings): these three families are the whole case set.
  Plus the solid check (gate, 2.0 walls, the mirror twin), each socket holding its pull-out (SF 1.1 x the worst pull at these
  forces under tau 6 MPa pi d over its bonded length, req_sockets in setup.json) and the assembled landing at 30 cm
  (duet/tools/node_landing.py: the drone with the node in place survives 30 cm, F).

Each family's limit is folded into its loads: every case's pieces and accel x 1 / limit (landing x 2), so the engine's one
criterion (worst <= 1, max_worst 1.0) is the requirement, and an index reported for a family is the engine's over that factor.
The run's setup keeps each family's governing cases (KEEP, by interface load, the prep's score); setup.json "cases_all" holds every
case and duet/tools/node_req_check.py rates a mesh (the drawn node, a run's result) on all of them.
    install(duet.overseer.topo_prep)   # before its main(): frame_loads, part_setup, write
"""
import math
import numpy as np

H_CM = 30.0                                   # cm, the drop (DEFAULT, the coordinator)
G0 = 9.81
V_LAND = math.sqrt(2.0 * G0 * H_CM / 100.0)   # 2.43 m/s
TILTS = (15.0, 30.0)                          # deg, with the flat drop (tilt 0)
AZ = tuple(range(0, 360, 45))
V_HIT = 1.5                                   # m/s, Spark 4 Dec: "We will not keep ve faster than 1.5"
HAND_N = 50.0                                 # N (topo/handling.py, E)
LIMIT = {"land30": 0.5, "hit": 1.0, "hand": 1.0}
FACTOR = {k: 1.0 / v for k, v in LIMIT.items()}
KEEP = {"land30": 6, "hit": 3, "hand": 3}     # the run's governing cases a family (DEFAULT); the check takes every case
TAU, SF = 6.0, 1.1                            # bond shear MPa (landing_model CAP_V2, E), SAFETY["crash"] (E)
AXES = (("+x", (1, 0, 0)), ("-x", (-1, 0, 0)), ("+y", (0, 1, 0)), ("-y", (0, -1, 0)), ("+z", (0, 0, 1)), ("-z", (0, 0, -1)))


def family(name):
    return str(name).split(" ", 1)[0]


def frame_loads(TP, frame, assembly, log=print):
    """the requirement's cases on the drone: [dict(name, kind, base, d, g, nodes, at?)] as topo_prep.frame_loads returns them"""
    import json, time
    import landing as LD
    import impact as IM
    import frame as FR
    from duet.bumpers import v2land as VL
    t0 = time.time(); cases = []; skipped = []
    M = LD.model(frame, assembly)
    N = M.contact_X; cg = M.cg

    def add(fam, nm, c, v):
        r = IM.run_case(M, c, v_ref=v, keep_ref=True)
        ref = r.get("_ref")
        if ref is None:
            skipped.append(dict(case=nm, why=(r.get("at_v_ref") or {}).get("note"), first_failure=r.get("first_failure")))
            return
        ff = r.get("first_failure") or {}
        cases.append(dict(name=f"{nm} ({ref['lam']:.1f} g)", kind="drop" if fam == "land30" else fam, base="", d=np.asarray(c["d"], float),
                          g=float(ref["lam"]), h_cm=LD.h_cm(r["v_survive_mps"]), frame_first_failure=f"{ff.get('check')}: {ff.get('where')}",
                          after_failure=bool(ref["after_failure"]), nodes=TP._node_forces(M, ref["f"])))

    add("land30", "land30 tilt 0", VL._case(M, [0.0, 0.0, -1.0], "land30 tilt 0"), V_LAND)
    for t in TILTS:
        tr = math.radians(t)
        for a in AZ:
            ar = math.radians(a)
            d = np.array([math.sin(tr) * math.cos(ar), math.sin(tr) * math.sin(ar), -math.cos(tr)])
            nm = f"land30 tilt {t:.0f} az {a}"
            ci = int(np.argmax(N @ d))
            try:
                far, R = VL.ground_stops(N, ci, d, cg, pose=True)
                c = dict(kind="corner", name=nm, d=d, n=d, g=1.0, touch=[ci], single=far, supports=VL.ground_supports(N, ci, far, d, R))
            except Exception:                                      # noqa: BLE001  (no stop pair: the hull face the fall meets)
                c = VL._case(M, d, nm)
            add("land30", nm + f" on {M.node_names[M.contact_nodes[ci]]}", c, V_LAND)
    for lab, e in AXES:
        add("hit", f"hit {lab} 1.5 m/s", VL._case(M, list(e), f"hit {lab}"), V_HIT)
    log(f"requirement: {len(cases)} landing and hit cases in {time.time() - t0:.0f} s; frame broke below the speed in "
        f"{[s['case'] for s in skipped]}; landing drops the frame survives: lowest {min(c['h_cm'] for c in cases if c['kind'] == 'drop')} cm")
    # handling: 50 N on each node along each axis, the drone held at its core body (all six), frame.py's T3 model
    t0 = time.time()
    Mt = FR.Model(json.load(open(frame)), layers=True, assembly=assembly)
    K, _ = Mt.assemble()
    b = next((b_ for b_ in Mt.bodies if b_.get("name") == "core"), None) or max(Mt.bodies, key=lambda b_: b_["mass"])
    m0 = b["master"]
    cons = [(m0, e) for e in np.eye(3)] + [(m0, e, "r") for e in np.eye(3)]
    names = [n for i, n in enumerate(Mt.node_names) if i != m0 and not n.startswith("X") and n not in ("PACK", "SEAT")]
    rhs, keys = [], []
    for n in names:
        i = Mt.node_names.index(n)
        for lab, e in AXES:
            F = np.zeros(6 * Mt.n); F[6 * i:6 * i + 3] = HAND_N * np.asarray(e, float)
            rhs.append(F); keys.append((n, lab, np.asarray(e, float)))
    sols = Mt.solve(None, cons, K, None, rhs_list=rhs)
    for (n, lab, e), (u, _) in zip(keys, sols):
        f = Mt.member_forces(u)
        cases.append(dict(name=f"hand 50 N on {n} {lab}", kind="hand", base="", at=n, d=e, g=0.0, nodes=TP._node_forces(Mt, f)))
    log(f"requirement: handling {len(keys)} cases ({len(names)} nodes x 6) held at {b.get('name', m0)} in {time.time() - t0:.0f} s")
    frame_loads.skipped = skipped
    return cases


def install(TP, log=print):
    """the requirement into duet.overseer.topo_prep for this process (before main(); a rod room installs over it)"""
    import json, os
    if getattr(TP, "_req_installed", False):
        return
    TP._req_installed = True
    TP.LAND_KEEP = 999; TP.CASES_PER_PART = 999; TP.GOVERN = "(none: the requirement's cases)"
    TP.frame_loads = lambda frame, assembly: frame_loads(TP, frame, assembly)
    orig_ps = TP.part_setup

    def part_setup(D, A, name, key, cases, *a, **k):
        """the part's setup on the requirement's cases (handling only on its own nodes); each socket's worst pull and end moment
        at the requirement's forces and its pull-out at its full depth (req_sockets)"""
        nodes = TP.part_nodes(D, name)
        cs = [c for c in cases if c["kind"] != "hand" or c.get("at") in nodes]
        S, orig = orig_ps(D, A, name, key, cs, *a, **k)
        rows = []
        for q in (S.socks.values() if isinstance(S.socks, dict) else S.socks):
            u = np.asarray(q["u"], float); u /= np.linalg.norm(u)
            d = 6.0 if 2 * float(q["R0"]) > 4.5 else 3.0
            pull, mom, wp, wm = 0.0, 0.0, "", ""
            for c in cs:
                fm = (c["nodes"].get(q["node"]) or {}).get(q["other"])
                if fm is None:
                    continue
                p = float(np.asarray(fm[0], float) @ u); Mv = np.asarray(fm[1], float); m = float(np.linalg.norm(Mv - u * (Mv @ u)))
                if p > pull:
                    pull, wp = p, c["name"]
                if m > mom:
                    mom, wm = m, c["name"]
            depth = float(q.get("_rr_depth0", q["depth"]))
            cap = TAU * math.pi * d * depth
            rows.append(dict(socket=q["nm"], rod_d_mm=d, depth_mm=round(depth, 2), pull_N=round(pull, 1), pull_case=wp[:60],
                             moment_Nmm=round(mom, 1), moment_case=wm[:60], L_pull_mm=round(SF * pull / (TAU * math.pi * d), 2),
                             pullout_full_depth=round(SF * pull / cap, 3)))
        S.req_sockets = rows
        S.notes.append("requirement (duet/lib/node_req.py): " + ", ".join(f"{k} x {FACTOR[k]:g} (limit {LIMIT[k]:g})" for k in LIMIT))
        return S, orig
    TP.part_setup = part_setup
    orig_w = TP.write

    def write(S, outdir, *a, **k):
        """every case scaled by its family's factor; setup.json cases = each family's KEEP governing cases, cases_all = every case"""
        for c in S.cases:
            f = FACTOR.get(family(c["name"]), 1.0)
            c["pieces"] = [(nm, (np.asarray(F, float) * f).tolist()) for nm, F in c["pieces"]]
            if c.get("accel") is not None:
                c["accel"] = (np.asarray(c["accel"], float) * f).tolist()
            if c.get("score") is not None:
                c["score"] = round(float(c["score"]) * f, 1)
        js = orig_w(S, outdir, *a, **k)
        allc = js["cases"]
        pick = []
        for fam, n in KEEP.items():
            pick += sorted([c for c in allc if family(c["name"]) == fam], key=lambda c: -(c.get("score") or 0.0))[:n]
        js["cases_all"] = allc; js["cases"] = pick
        js["requirement"] = dict(h_cm=H_CM, v_land=round(V_LAND, 3), tilts=[0.0] + list(TILTS), az=list(AZ), v_hit=V_HIT, hand_N=HAND_N,
                                 limit=LIMIT, factor=FACTOR, keep=KEEP, tau_MPa=TAU, sf=SF,
                                 frame_broke_below=getattr(frame_loads, "skipped", []))
        js["req_sockets"] = getattr(S, "req_sockets", [])
        json.dump(js, open(os.path.join(outdir, "setup.json"), "w"), indent=1)
        return js
    TP.write = write
