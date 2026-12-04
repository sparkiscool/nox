"""Duet test T4: impact energy (duet/SPEC.md section 3, T4) on the frame model of duet/tests/frame.py.

Method (incremental, event-driven, exact for the piecewise-linear model):
  The drone meets a rigid wall or floor moving along d (the 14 crash directions of T3; the 3-2-1 supports on the hull face the
  CG ray leaves through, as T3). Every mass is loaded along d by m g lambda (the T3 pattern) and the load factor lambda (in g)
  rises from 0. Between events the model is linear: K_s u = lambda F_ref - F0_s, so u = u0 + lambda uF, every member force,
  spring deflection and contact reaction is affine in lambda, and the next event is found in closed form:
    - a member reaches its Euler load (pinned ends, pi^2 E I / L^2, the T3 convention; option k_factor="chart" uses
      pi^2 E I / (K L)^2 with K from its end springs' alignment-chart formula for EVERY member, rigid sockets K 0.5):
      it becomes a constant-force element at that load (axial stiffness ~0, bending kept: the post-buckling plateau);
    - a spring axis reaches the end of its law segment (rigid -> soft past its preload -> its stop);
    - a contact node's reaction turns to a pull: it lifts off (never below 3, as T3).
  Failure (the first of, checked on 24 samples a segment and bisected): a socket's pull-out, side bearing or end moment, a rod or
  tube's stress |N| / A + M c / I (a buckled rod adds P delta c / I, delta = (2 / pi) sqrt(L shortening), the half-sine's
  amplitude), a spring's force over its capacity (capacities.decoupler_N or its capacity_N), the cage reaching a protected part
  (T3's clearance check), or a mechanism (the solve fails). Euler alone is not a failure: the member goes to its plateau.
  The stored energy U(lambda) = integral of lambda F_ref . du is exact per segment (F_ref . uF (l1^2 - l0^2) / 2). The drone's
  kinetic energy goes into the structure (quasi-static, a rigid wall, no rebound): survivable speed v = sqrt(2 U_fail / m)
  (U in N mm, m in g gives m/s). At v = 3 m/s (U = m v^2 / 2) the load factor is the deceleration every mass carries in this
  quasi-static field (all rigid bodies alike, reported per body), and the largest contact force and member force there.
  Per member at first failure: the joint rotation each end's spring takes (rad), for the sleeve's travel.
  A decoupled body (a rigid body that no member touches and only springs hold, e.g. a pack on its crash seat) gets its own peak
  as well (decoupled_bodies): its kinetic energy m v^2 / 2 at v goes into its springs' laws along d with the frame taken as
  stopped at once (an upper bound on its travel and seat force): travel x* where the seat's work reaches m v^2 / 2, peak
  decel F(x*) / (m g), reported as min(that, the frame's lambda); if the seat's stop is reached first it is "bottomed" (the
  residual energy reported, its decel then at least the frame's lambda).
  Limits: quasi-static (no wave effects; the frame still carries a decoupled body's full lambda m g through its seat and stop,
  so the seat's force cap is credited only in the per-body estimate), a buckled member never unloads, contact friction is the
  3-2-1 supports' (no sliding).
Speed: a few hundred ms a direction on a 50-node frame.
"""
import os
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")          # small dense solves: threaded BLAS is ~100x slower here

import math
import numpy as np

import frame as F

FAIL_KEYS = ["pullout_i", "pullout_j", "side_i", "side_j", "moment_i", "moment_j", "stress"]
N_SAMPLES = 24
LAMBDA_MAX = 3000.0


def _affine_states(model, cons, buckled, sst):
    K, F0 = model.assemble(buckled=buckled, spring_state=sst)
    Fref = model._Fref
    (uF, RF), (u0, R0) = model.solve(None, cons, K, None, rhs_list=[Fref, -F0])
    f0 = model.member_forces(u0, buckled); f1 = model.member_forces(u0 + uF, buckled)
    s0 = model.spring_defl(u0); s1 = model.spring_defl(u0 + uF)
    return dict(uF=uF, u0=u0, RF=RF, R0=R0, f0=f0, fF=f1 - f0, s0=s0, sF=s1 - s0)


def _utils_at(model, st, lam, buckled, pcr_use, case):
    """failure utilisation (max over every check) at lambda, and its detail"""
    f = st["f0"] + lam * st["fF"]; u = st["u0"] + lam * st["uF"]
    U = F.member_utils(model, f)
    best = (0.0, "", "")
    for q, nm in enumerate(F.UTIL_NAMES):
        if nm == "euler":
            continue
        k = int(np.argmax(U[:, q]))
        if U[k, q] > best[0]:
            best = (float(U[k, q]), nm, model.members[k]["name"])
    for k, P in buckled.items():                                     # a buckled rod's bending from its shortening
        m = model.members[k]; ul = F.local_u(m, u); short = max(0.0, -(ul[6] - ul[0]) - P / (m["E"] * m["A"] / m["L"]))
        delta = (2.0 / math.pi) * math.sqrt(m["L"] * short)
        sig = (P / m["A"] + P * delta * m["c"] / m["I"]) / m["strength"]
        if sig > best[0]:
            best = (float(sig), "buckled rod stress", m["name"])
    for s, d in zip(model.springs, st["s0"] + lam * st["sF"]):
        if s["cap"]:
            dl = F.spring_local(s, d)
            fm = float(np.linalg.norm([s["laws"][a].force(dl[a]) for a in range(len(s["laws"]))]))
            if fm / s["cap"] > best[0]:
                best = (fm / s["cap"], "spring capacity", s["name"])
    if model.protected:
        cl = F.clearance_check(model, u)
        for p, (a, x) in zip(model.protected, cl):
            if x > best[0]:
                best = (x, "protected clearance", p["name"])
    return best


def _next_events(model, st, lam0, buckled, sst, touch_ids, cons, case, pcr):
    """the smallest lambda > lam0 at which the state changes: (lambda, kind, index)"""
    best = (LAMBDA_MAX, None, None)
    N0, NF = st["f0"][:, 6], st["fF"][:, 6]
    for k, m in enumerate(model.members):
        if k in buckled or NF[k] >= -1e-12:
            continue
        l = (-pcr[k] - N0[k]) / NF[k]
        if lam0 + 1e-9 < l < best[0]:
            best = (l, "buckle", k)
    for si, s in enumerate(model.springs):
        d0, dF = st["s0"][si], st["sF"][si]
        if s["iso"]:
            law = s["laws"][0]; cur = sst.get(s["k"]) if sst else None; seg = cur[0] if cur else 0
            lo, hi = law.bounds(seg)
            if np.isfinite(hi):
                a, b, c = dF[:3] @ dF[:3], 2 * d0[:3] @ dF[:3], d0[:3] @ d0[:3] - hi * hi
                disc = b * b - 4 * a * c
                if a > 1e-18 and disc >= 0:
                    for r in ((-b + math.sqrt(disc)) / (2 * a), (-b - math.sqrt(disc)) / (2 * a)):
                        if lam0 + 1e-9 < r < best[0]:
                            best = (r, "spring", (si, 0))
            continue
        dl0, dlF = s["R"] @ d0[:3], s["R"] @ dF[:3]
        cur = sst.get(s["k"]) if sst else None
        for a in range(3):
            law = s["laws"][a]
            if len(law.segs) == 1:
                continue
            seg = cur[a][0] if cur else 0; lo, hi = law.bounds(seg)
            for target in (hi, -hi, lo, -lo):
                if not np.isfinite(target) or abs(dlF[a]) < 1e-15 or (target == 0.0):
                    continue
                l = (target - dl0[a]) / dlF[a]
                if lam0 + 1e-9 < l < best[0]:
                    best = (l, "spring", (si, a))
    if not case.get("single") and len(touch_ids) > 3:
        for r, (i, d) in enumerate(cons):
            if abs(float(d @ case["n"])) > 0.999 and st["RF"][r] > 1e-12:
                l = -st["R0"][r] / st["RF"][r]
                if lam0 + 1e-9 < l < best[0]:
                    best = (l, "liftoff", i)
    return best


def _decoupled(model):
    """bodies only springs hold: {name: (mass_g, [spring indices], node set)}"""
    out = {}
    for b in model.bodies:
        nodes = set(b["nodes"]) | {b["master"]}
        if any(m["i"] in nodes or m["j"] in nodes for m in model.members):
            continue
        sp = [si for si, s in enumerate(model.springs) if (s["i"] in nodes) != (s["j"] in nodes)]
        if sp:
            out[b["name"]] = (b["mass"] + float(sum(model.mass[i] for i in nodes)), sp, nodes)
    return out


def _seat_force(model, sp, nodes, d, x):
    """force along d (N) the springs sp carry when the body moves x mm along d relative to the frame"""
    f = 0.0
    for si in sp:
        s = model.springs[si]; sg = 1.0 if s["j"] in nodes else -1.0            # the body's end moves +x d
        if s["iso"]:
            f += abs(s["laws"][0].force(x))
        else:
            dl = s["R"] @ (sg * x * d); fl = np.array([s["laws"][a].force(dl[a]) for a in range(3)])
            f += sg * float(d @ (s["R"].T @ fl))
    return f


def decoupled_bodies(model, d, v, lam_frame, n=4000):
    """per decoupled body: travel, seat force and peak decel when its kinetic energy at v goes into its seat (frame stopped)"""
    res = {}
    for name, (mg, sp, nodes) in _decoupled(model).items():
        E = 0.5 * mg * v ** 2                                                     # N mm
        stops = []
        for si in sp:
            for law in model.springs[si]["laws"]:
                if law.stop_f is not None:
                    stops.append(law.stop_d)
        xmax = (max(stops) if stops else 200.0) * 1.5
        xs = np.linspace(0.0, xmax, n + 1); fs = np.array([_seat_force(model, sp, nodes, d, x) for x in xs])
        W = np.concatenate([[0.0], np.cumsum(0.5 * (fs[1:] + fs[:-1]) * np.diff(xs))])
        kt = np.diff(fs) / np.diff(xs)
        hit = np.where(W >= E)[0]
        stop_i = np.where(kt > 0.1 * F.K_STOP)[0]
        i_stop = int(stop_i[0]) if len(stop_i) else None
        if len(hit) and (i_stop is None or hit[0] <= i_stop):
            k = int(hit[0]); x = float(np.interp(E, W[max(k - 1, 0):k + 1], xs[max(k - 1, 0):k + 1])); fx = float(np.interp(x, xs, fs))
            est = fx / (mg * F.G_ACC)
            res[name] = dict(mass_g=round(mg, 1), travel_mm=round(x, 2), seat_force_N=round(fx, 1), bottomed=False,
                             decel_g=round(min(est, lam_frame), 1), seat_estimate_g=round(est, 1))
        else:
            xs_ = float(xs[i_stop]) if i_stop is not None else float(xs[-1]); Ws = float(W[i_stop]) if i_stop is not None else float(W[-1])
            res[name] = dict(mass_g=round(mg, 1), travel_mm=round(xs_, 2), seat_force_N=round(float(fs[i_stop if i_stop is not None else -1]), 1),
                             bottomed=True, residual_energy_Nmm=round(E - Ws, 1), decel_g=round(lam_frame, 1),
                             note="seat stroke used up: the rest goes through the stop, the body's decel at least the frame's")
    return res


def run_case(model, case, k_factor="pinned", v_ref=3.0, max_events=500, keep_ref=False):
    """one direction: the event-driven path to first failure; returns the record (keep_ref: also the state at v_ref, member
    end forces f and the deceleration lam in g, as out["_ref"], for loads at a drop height: topo_prep pass 8)"""
    model._Fref = model.load_vector(1.0, case["d"])
    pcr = np.array([m["Pcr"] if k_factor == "pinned" else m["Pcr_chart"] for m in model.members])
    # the initial contact set: the T3 lift-off iteration on the linear model
    r = F.solve_case(model, dict(case, g=1.0))
    touch = list(r["touch"])
    buckled, sst = {}, None
    lam, W = 0.0, 0.0; m_tot = model.total_mass; W_ref = 0.5 * m_tot * v_ref ** 2
    at_ref = None; events = []; fail = None; st = None; cons = None
    W_fail, st_fail, buck_fail, sst_fail = None, None, None, None
    after = None                                                  # why the run past the failure (for the 3 m/s state) stopped
    for it in range(max_events):
        cons = F.case_constraints(model, case, touch)
        try:
            st = _affine_states(model, cons, buckled, sst)
            uFF = float(model._Fref @ st["uF"].reshape(-1))
            if uFF <= 0:
                raise RuntimeError("no stiffness")
        except (RuntimeError, np.linalg.LinAlgError):
            if fail is None:
                fail = dict(lam=lam, check="mechanism (collapse)", where="after " + (events[-1]["what"] if events else "start"))
                W_fail, st_fail, buck_fail, sst_fail = W, None, dict(buckled), sst
            after = "mechanism"; break
        lam_e, kind, idx = _next_events(model, st, lam, buckled, sst, [model.contact_nodes[i] for i in touch], cons, case, pcr)
        if fail is None:                                          # failure inside [lam, lam_e]?
            grid = np.linspace(lam, lam_e, N_SAMPLES + 1)[1:]
            lf = None
            for g in grid:
                if _utils_at(model, st, g, buckled, pcr, case)[0] >= 1.0:
                    lf = g; break
            if lf is not None:
                gi = list(grid).index(lf); lo, hi = (grid[gi - 1] if gi > 0 else lam), lf
                for _ in range(40):
                    mid = 0.5 * (lo + hi)
                    lo, hi = (mid, hi) if _utils_at(model, st, mid, buckled, pcr, case)[0] < 1.0 else (lo, mid)
                lam_e, kind = hi, "fail"
        W_e = W + uFF * (lam_e ** 2 - lam ** 2) / 2.0
        if at_ref is None and W_e >= W_ref:
            l_r = math.sqrt(max(lam ** 2 + 2.0 * (W_ref - W) / uFF, 0.0))
            u = st["u0"] + l_r * st["uF"]; f = st["f0"] + l_r * st["fF"]; R = st["R0"] + l_r * st["RF"]
            at_ref = dict(lam=l_r, R=R.copy(), cons=list(cons), f=f, u=u, after_failure=fail is not None or kind == "fail")
        W, lam = W_e, lam_e
        if kind == "fail":
            b_ = _utils_at(model, st, lam, buckled, pcr, case)
            fail = dict(lam=lam, check=b_[1], where=b_[2], util=b_[0])
            W_fail, st_fail, buck_fail, sst_fail = W, st, dict(buckled), sst
            if at_ref is not None:
                break
            continue                                              # on past the failure, checks off, to the 3 m/s state only
        if kind is None:
            if fail is None:
                fail = dict(lam=lam, check="no failure up to lambda max", where=""); W_fail, st_fail = W, st
            after = "lambda max"; break
        if fail is not None and at_ref is not None:
            break
        if kind == "buckle":
            buckled[idx] = float(pcr[idx]); events.append(dict(lam=round(lam, 2), what=f"buckled {model.members[idx]['name']}", after_failure=fail is not None))
        elif kind == "spring":
            u = st["u0"] + lam * st["uF"] + 1e-9 * st["uF"] * max(1.0, lam)
            sst = F.spring_states(model, u if np.any(st["uF"]) else st["u0"])
            si, a = idx; events.append(dict(lam=round(lam, 2), what=f"spring {model.springs[si]['name']} segment change", after_failure=fail is not None))
        elif kind == "liftoff":
            ci = model.contact_nodes.index(idx); touch.remove(ci)
            events.append(dict(lam=round(lam, 2), what=f"lift-off {model.node_names[idx]}", after_failure=fail is not None))
    if fail is None:
        fail = dict(lam=lam, check="event limit", where=""); W_fail, st_fail = W, st
    W = W_fail; st = st_fail
    # the state at failure
    out = dict(name=case["name"], d=np.round(case["d"], 4).tolist(), touch=[model.node_names[model.contact_nodes[i]] for i in touch],
               energy_Nmm=round(W, 2), lambda_fail_g=round(fail["lam"], 2) if fail else None,
               v_survive_mps=round(math.sqrt(2.0 * W / m_tot), 3), first_failure=fail, events=events[:60], n_events=len(events),
               buckled=[model.members[k]["name"] for k in (buck_fail if buck_fail is not None else buckled)])
    if st is not None:
        u = st["u0"] + fail["lam"] * st["uF"] if fail else st["u0"]
        rots = {}
        for m in model.members:
            if m["rcov"]:
                a_, b_ = F.joint_rotations(m, u); rots[m["name"]] = (round(a_, 4), round(b_, 4))
        out["joint_rotation_rad_at_failure"] = rots
        sp = F.spring_results(model, u)
        out["springs_at_failure"] = [{k: (round(v, 3) if isinstance(v, float) else v) for k, v in s.items()} for s in sp]
    if at_ref is not None:
        Rn = [abs(float(rr)) for (i, d), rr in zip(at_ref["cons"], at_ref["R"]) if abs(float(d @ case["n"])) > 0.999]
        N = at_ref["f"][:, 6]; kN = int(np.argmax(np.abs(N)))
        dec = decoupled_bodies(model, np.asarray(case["d"], float), v_ref, at_ref["lam"])
        out["at_v_ref"] = dict(v_mps=v_ref, decel_g=round(at_ref["lam"], 1), after_failure=bool(at_ref["after_failure"]),
                               body_decel_g={b["name"]: (dec[b["name"]]["decel_g"] if b["name"] in dec else round(at_ref["lam"], 1)) for b in model.bodies},
                               decoupled=dec,
                               peak_node_force_N=round(max(Rn), 1), peak_member_force_N=round(float(abs(N[kN])), 1),
                               peak_member=model.members[kN]["name"], failed_before=bool(at_ref["after_failure"]),
                               springs=[{k: (round(v, 3) if isinstance(v, float) else v) for k, v in s.items()} for s in F.spring_results(model, at_ref["u"])])
    else:
        out["at_v_ref"] = dict(v_mps=v_ref, failed_before=True, note=f"the model collapsed ({after}) before storing m v^2 / 2")
    if keep_ref and at_ref is not None:
        out["_ref"] = at_ref
    return out


def t4(model, k_factor="pinned", v_ref=3.0, corners=True, log=None):
    """test T4 over the 14 crash directions (one solve per contact face) and, reported apart, the corner hits"""
    N = model.contact_X; cg = model.cg
    per_dir, faces = [], {}
    for d in F.crash_dirs():
        touch, nrm = F.contact(N, d, cg); key = tuple(sorted(touch))
        if key not in faces:
            c = dict(kind="crash", name=f"impact dir ({d[0]:+.2f} {d[1]:+.2f} {d[2]:+.2f}) on " + "-".join(model.node_names[model.contact_nodes[i]] for i in touch),
                     d=d, n=nrm, g=1.0, touch=touch)
            faces[key] = run_case(model, c, k_factor, v_ref)
            if log:
                r = faces[key]; log(f"  {r['v_survive_mps']:6.2f} m/s  {r['first_failure']['check'] if r['first_failure'] else ''}: {r['first_failure']['where'] if r['first_failure'] else ''}  {c['name']}")
        r = dict(faces[key]); r["dir"] = np.round(d, 4).tolist(); per_dir.append(r)
    out = dict(k_factor=k_factor, v_ref_mps=v_ref, mass_g=round(model.total_mass, 1), directions=per_dir)
    vs = [r["v_survive_mps"] for r in per_dir]; k = int(np.argmin(vs))
    out["v_survive_min_mps"] = dict(value=vs[k], dir=per_dir[k]["dir"], case=per_dir[k]["name"], failure=per_dir[k]["first_failure"])
    out["v_survive_mean_mps"] = round(float(np.mean(vs)), 3)
    refs = [r["at_v_ref"] for r in per_dir]
    ok = [a for a in refs if "decel_g" in a]
    out["at_v_ref_worst"] = dict(failed_dirs=sum(a["failed_before"] for a in refs), note="past a failure the checks are off (the structure as modelled, elastic and plateaus)",
                                 decel_g_max=max((a["decel_g"] for a in ok), default=None),
                                 peak_node_force_N_max=max((a["peak_node_force_N"] for a in ok), default=None),
                                 peak_member_force_N_max=max((a["peak_member_force_N"] for a in ok), default=None))
    if corners:
        cs = [c for c in F.build_cases(model, "full") if c["kind"] == "corner"]
        cr = []
        for c in cs:
            c = dict(c, g=1.0); rr = run_case(model, c, k_factor, v_ref); cr.append(rr)
        if cr:
            k = int(np.argmin([r["v_survive_mps"] for r in cr]))
            out["corners"] = dict(v_survive_min_mps=cr[k]["v_survive_mps"], case=cr[k]["name"], failure=cr[k]["first_failure"],
                                  v_survive_mean_mps=round(float(np.mean([r["v_survive_mps"] for r in cr])), 3),
                                  cases=[dict(name=r["name"], v=r["v_survive_mps"], failure=r["first_failure"]) for r in cr])
    return out
