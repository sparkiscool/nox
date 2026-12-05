"""Spark's requirement for every printed Overseer part (5 Dec, drone-duo: "i just want you to make this drone topology generated and
actually pasws the strength we need it to be to function properly and not break apartt"): the load cases each part must pass as a
hard pass / fail, in topo_prep's case form (per case the frame model's member-end forces at each node). DEFAULT (the coordinator's
setting of it, 5 Dec); the method and its alternatives are at the top of duet/overseer/NOTES.md's topology section.

  landing   a 30 cm drop (2.43 m/s): flat (on the face of the hull the CG ray leaves through, v2land._case), and tilts of 15 and
            30 deg at azimuths every 45 deg (17 cases), each first on the foot furthest along the fall, the drone turning about it
            until two more points meet the ground (v2land.ground_stops / ground_supports; the nodes' requirement builds them the
            same way, duet/lib/node_req.py, so every part sees one landing set). duet/tests/landing.py's model (frame.py with the print
            layers, impact.py's event path with v2land's node-only checks) followed to the state that stores m v^2 / 2: the
            member-end forces there, and the frame's deceleration there as every held part's g. A case whose drawn frame gives
            under 30 cm is kept (the path runs on past the failure as modelled, elastic and plateaus) and flagged. Limit 0.5
            (dimensions.md L: landing <= 0.5), so its loads go in x 2 and pass at 1.0.
  hit       the cage into a wall at 1.5 m/s (Spark's top speed), the 6 face directions, through the hull face it meets first; the
            same event path to the state that stores m v^2 / 2. Limit 1.0.
  handling  50 N on any one cage member or node (dimensions.md L): at each cage and pod node in the 6 axis directions, and at the
            middle of each member in its 4 directions across it, with the drone standing on its feet (the flat landing's
            3-2-1 supports), linear, the drone's weight left out. A middle load reaches the member's two end nodes as its
            fixed-end forces (rigid ends, P / 2 and P L / 8: the frame's sockets are rigid, so these are its own). Limit 1.0.
  thrust    13 N on each motor plate (topo_prep's flight case). Limit 0.5 (x 2).
Dropped: the 35 g corner and face hits and the 6 g landings of frame.py's T3 (Spark: not worried about aerial collisions).
Every number is F (frame model) unless tagged.

    python3 -m duet.overseer.req_loads <frame.json> <assembly.json>     # prints the cases' decelerations and peak forces
"""
import os
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")
import sys, math, json, time
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(ROOT, "duet", "tests"))

H_CM = 30.0                 # the landing drop (DEFAULT, Spark's requirement as the coordinator set it, 5 Dec)
TILTS = (0.0, 15.0, 30.0)   # deg; azimuths every 45 deg for the tilted ones
V_HIT = 1.5                 # m/s, the wall hit (Spark's top speed)
HAND_N = 50.0               # N, handling (dimensions.md L)
LIMIT = dict(landing=0.5, hit=1.0, handling=1.0, thrust=0.5)
CLS = dict(landing="crash", hit="crash", handling="misuse", thrust="flight")   # the load classes as before (topo/material.py)
HAND_KINDS = ("cage", "pod")
HIT_GATE = ("wall +x", "wall -x", "wall +y", "wall -y")   # the coordinator (5 Dec, DEFAULT): a wall hit is horizontal; -z is inside
# the 30 cm landing, +z is a ceiling (Spark: "I mainly worry about landing"), both computed for the record and left out of the gate


def _nodes_of(M, f, extra=None):
    """member-end forces as the node feels them: {node: {other: (F, M, member)}} (topo_prep._node_forces); extra {k: 12-vector}
    adds a member's fixed-end forces (local) before the turn"""
    names = M.node_names; out = {}
    for k, m in enumerate(M.members):
        fk = f[k] + (extra[k] if extra and k in extra else 0.0)
        Rm = m["R"]
        for e, n in ((0, m["i"]), (1, m["j"])):
            Fg = -(Rm.T @ fk[6 * e:6 * e + 3]); Mg = -(Rm.T @ fk[6 * e + 3:6 * e + 6])
            other = m["j"] if e == 0 else m["i"]
            out.setdefault(names[n], {})[names[other]] = (Fg, Mg, m["name"])
    return out


def _case(FR, M, d, name):
    d = np.asarray(d, float); d /= np.linalg.norm(d)
    touch, nrm = FR.contact(M.contact_X, d, M.cg)
    return dict(kind="crash", name=name + " on " + "-".join(M.node_names[M.contact_nodes[i]] for i in touch), d=d, n=nrm, g=1.0,
                touch=touch)


def landing_dirs():
    out = []
    for t in TILTS:
        if t == 0.0:
            out.append(("flat", [0.0, 0.0, -1.0])); continue
        tr = math.radians(t)
        for a in range(0, 360, 45):
            ar = math.radians(a)
            out.append((f"tilt{t:.0f} az{a}", [math.sin(tr) * math.cos(ar), math.sin(tr) * math.sin(ar), -math.cos(tr)]))
    return out


def hit_dirs():
    out = []
    for ax, nm in ((0, "x"), (1, "y"), (2, "z")):
        for s in (1, -1):
            d = [0.0, 0.0, 0.0]; d[ax] = float(s); out.append((f"wall {'+' if s > 0 else '-'}{nm}", d))
    return out


def tilted_case(FR, M, d, nm):
    """a tilted landing as the nodes' requirement builds it (duet/lib/node_req.py, the rod-room worker, 5 Dec): the first foot along
    the fall, the drone turned about it until two more points meet the ground (v2land.ground_stops / ground_supports, one_foot's
    construction at any azimuth); where no stop pair is found, the hull face the fall meets"""
    from duet.bumpers import v2land as VL
    N = M.contact_X; d = np.asarray(d, float); d /= np.linalg.norm(d)
    ci = int(np.argmax(N @ d))
    try:
        far, R = VL.ground_stops(N, ci, d, M.cg, pose=True)
        return dict(kind="corner", name=nm + f" on {M.node_names[M.contact_nodes[ci]]}", d=d, n=d, g=1.0, touch=[ci], single=far,
                    supports=VL.ground_supports(N, ci, far, d, R))
    except Exception:                                              # noqa: BLE001
        return _case(FR, M, d, nm)


def energy_cases(FR, IM, M, dirs, v, kind, log=print):
    out = []
    for nm, d in dirs:
        c = tilted_case(FR, M, d, nm) if (kind == "landing" and nm != "flat") else _case(FR, M, d, nm)
        r = IM.run_case(M, c, v_ref=v, keep_ref=True)
        ref = r.get("_ref")
        if ref is None:
            log(f"  {kind} {c['name'][:60]}: the model collapsed before storing m v^2 / 2: left out ({r.get('first_failure')})")
            continue
        lf = r.get("lambda_fail_g"); lam = float(ref["lam"])
        after = bool(lf is not None and lam > float(lf) + 1e-6)
        ff = r.get("first_failure") or {}
        out.append(dict(name=f"{kind} {c['name']}"[:100], kind=kind, d=np.asarray(c["d"], float), g=lam, nodes=_nodes_of(M, ref["f"]),
                        v=v, h_cm=round(100.0 * v * v / (2 * 9.81), 1), v_first_fail=r.get("v_survive_mps"), after_failure=after,
                        first_fail=f"{ff.get('check')}: {(ff.get('where') or '')[:60]}" if ff else None,
                        factor=1.0 / LIMIT[kind], cls=CLS[kind], limit=LIMIT[kind]))
        log(f"  {out[-1]['name'][:60]}: {lam:.1f} g ({len(out)} of {len(dirs)})")
    return out


def handling_cases(FR, M, kinds, log=print):
    """50 N at each cage / pod node (6 directions) and at each member's middle (4 directions across it), feet held"""
    K, _ = M.assemble()
    flat = _case(FR, M, [0, 0, -1.0], "flat")
    cons = FR.case_constraints(M, flat, flat["touch"])
    loads = []                                       # (name, F (6n), extra {k: local 12}, ext {node: F})
    for i, nm in enumerate(M.node_names[:M.n_nodes]):
        if kinds.get(nm) not in HAND_KINDS:
            continue
        for ax in range(3):
            for s in (1.0, -1.0):
                P = np.zeros(3); P[ax] = s * HAND_N
                F = np.zeros(6 * M.n); F[6 * i:6 * i + 3] = P
                loads.append((f"handling {HAND_N:g} N at node {nm} along {'+' if s > 0 else '-'}{'xyz'[ax]}", F, None, {nm: P}))
    for k, m in enumerate(M.members):
        R = m["R"]; L = float(m["L"]); ex = np.array([1.0, 0, 0])
        for la, s in ((1, 1.0), (1, -1.0), (2, 1.0), (2, -1.0)):
            Pl = np.zeros(3); Pl[la] = s * HAND_N
            fe = np.zeros(12)                        # fixed-end forces on the member (local): the nodes hold a rigid-ended beam
            fe[0:3] = -Pl / 2; fe[3:6] = (L / 8.0) * np.cross(ex, -Pl)
            fe[6:9] = -Pl / 2; fe[9:12] = -(L / 8.0) * np.cross(ex, -Pl)
            F = np.zeros(6 * M.n)                    # the nodal loads: minus the fixed-end forces, turned to the drone frame
            F[6 * m["i"]:6 * m["i"] + 3] += -(R.T @ fe[0:3]); F[6 * m["i"] + 3:6 * m["i"] + 6] += -(R.T @ fe[3:6])
            F[6 * m["j"]:6 * m["j"] + 3] += -(R.T @ fe[6:9]); F[6 * m["j"] + 3:6 * m["j"] + 6] += -(R.T @ fe[9:12])
            dn = "yz"[la - 1]
            loads.append((f"handling {HAND_N:g} N at the middle of {m['name']} along its {'+' if s > 0 else '-'}{dn}", F, {k: fe}, {}))
    sols = M.solve(None, cons, K, None, rhs_list=[F for _, F, _, _ in loads])
    out = []
    for (nm, F, extra, ext), (u, _) in zip(loads, sols):
        f = M.member_forces(u)
        out.append(dict(name=nm, kind="handling", d=np.zeros(3), g=0.0, nodes=_nodes_of(M, f, extra), ext=ext,
                        factor=1.0 / LIMIT["handling"], cls=CLS["handling"], limit=LIMIT["handling"]))
    log(f"handling: {len(out)} cases ({HAND_N:g} N, feet held on the flat landing's supports)")
    return out


def req_cases(frame, assembly, log=print):
    """the cases, cached beside the frame file (req_cases.pkl, keyed on the frame's and assembly's contents and this file's), since
    the 23 event paths take about 30 min on a shared box (E)"""
    import pickle
    key = cache_key(frame, assembly)
    cp = os.path.join(os.path.dirname(os.path.abspath(frame)), "req_cases.pkl") if isinstance(frame, str) else None
    if cp and os.path.exists(cp):
        try:
            k0, cs = pickle.load(open(cp, "rb"))
            if k0 == key:
                log(f"requirement cases from {cp} ({len(cs)})")
                return gate(cs, log)
        except Exception:
            pass
    cs = _req_cases(frame, assembly, log)
    if cp:
        pickle.dump((key, cs), open(cp, "wb"))
    return gate(cs, log)


def cache_key(frame, assembly):
    import hashlib, inspect
    key = hashlib.sha1()
    for f in (frame, assembly):
        key.update(open(f, "rb").read() if isinstance(f, str) and os.path.exists(f) else json.dumps(f, default=str).encode())
    for fn in (_req_cases, energy_cases, handling_cases, tilted_case, _case, _nodes_of, landing_dirs, hit_dirs):   # the code that
        key.update(inspect.getsource(fn).encode())                                                                # computes them
    key.update(repr((H_CM, TILTS, V_HIT, HAND_N, LIMIT, CLS, HAND_KINDS)).encode())
    return key.hexdigest()


def gate(cs, log=print):
    """the cases that gate: every landing and handling case, the horizontal hits (HIT_GATE); the rest logged for the record"""
    out = [c for c in cs if c["kind"] != "hit" or c["name"].split(" on ")[0][len("hit "):] in HIT_GATE]
    kept = {id(c) for c in out}
    for c in cs:
        if id(c) not in kept:
            log(f"  record only, not gating: {c['name'][:60]} {c['g']:.1f} g, drawn frame first fail {c.get('v_first_fail')} m/s")
    return out


def _req_cases(frame, assembly, log=print):
    import landing as LD                        # the landing model (v2land's node-only checks, frame.py with the layers)
    import impact as IM
    import frame as FR
    t0 = time.time()
    M = LD.model(frame, assembly)
    v = math.sqrt(2 * 9.81 * H_CM / 100.0)
    land = energy_cases(FR, IM, M, landing_dirs(), v, "landing", log)
    log(f"landing: {len(land)} cases at {H_CM:g} cm ({v:.2f} m/s), decel {min(c['g'] for c in land):.1f} to "
        f"{max(c['g'] for c in land):.1f} g; drawn frame gives first under {H_CM:g} cm in "
        f"{sum(c['after_failure'] for c in land)} ({time.time() - t0:.0f} s)")
    t1 = time.time()
    hit = energy_cases(FR, IM, M, hit_dirs(), V_HIT, "hit", log)
    log(f"hit: {len(hit)} cases at {V_HIT} m/s, decel {min(c['g'] for c in hit):.1f} to {max(c['g'] for c in hit):.1f} g "
        f"({time.time() - t1:.0f} s)")
    J = json.load(open(frame)) if isinstance(frame, str) else frame
    hand = handling_cases(FR, M, dict(zip(J["node_names"], J["node_kinds"])), log)
    return land + hit + hand


def main():
    fr = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "overseer_duet.frame.json")
    asm = sys.argv[2] if len(sys.argv) > 2 else os.path.join(HERE, "overseer_duet.assembly.json")
    cs = req_cases(fr, asm)
    for c in cs:
        if c["kind"] == "handling":
            continue
        pk = max((float(np.linalg.norm(F)) for nd in c["nodes"].values() for F, _, _ in nd.values()), default=0.0)
        print(f"{c['name'][:70]:72s} {c['g']:6.1f} g  peak end force {pk:7.1f} N  first fail {c.get('v_first_fail')} m/s"
              f"{'  (past the drawn frame failure)' if c.get('after_failure') else ''}")
    hp = max(cs, key=lambda c: max((float(np.linalg.norm(F)) for nd in c["nodes"].values() for F, _, _ in nd.values()), default=0.0)
             if c["kind"] == "handling" else -1)
    print("largest handling end force in", hp["name"])


if __name__ == "__main__":
    main()
