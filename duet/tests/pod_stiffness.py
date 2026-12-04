"""Motor-mount stiffness (Spark 4 Dec: "the rods placement is not optimal especially around the motor mounts, they are almost all
parallel allowing the motormount to shift side to side"). For each pod node of a frame json, with the base body held (the heaviest
rigid body, as T5 does):

- lateral: a force across the arm in the horizontal plane (perpendicular to the arm's plan direction), N/mm
- vertical: a force along the motor axis, N/mm
- along the arm: a force along the arm's plan direction, N/mm
- torsion about the arm axis (the motor rolls sideways) and about the motor axis (it yaws), N m/rad
- at the prop hub (the pod node plus the motor axis up to the prop plane): a lateral force there, N/mm (rotation included)
- the first base-held mode with >= 25 % of its kinetic energy in the pod node (Hz)
- the members at the pod: the smallest angle between any two, and whether braces stand out of the arm's vertical plane on both
  sides (each member's lateral share of its direction, signed)

Frame-model numbers on C geometry and E masses: tag E (the repo's F).

    python3 duet/tests/pod_stiffness.py <frame.json> [--assembly <assembly.json>] [--out <json>]
"""
import os
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")
import sys, json, math, argparse
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import frame as F           # noqa: E402

FRAC = 0.25


def _unit(v):
    v = np.asarray(v, float); n = np.linalg.norm(v)
    return v / n if n > 1e-12 else v


def _arm_of(model, ref, base_master):
    """the pod's arm: its member whose far end is on the base body (else its stiffest member)"""
    best = None
    for m in model.members:
        if ref not in (m["i"], m["j"]):
            continue
        o = m["j"] if m["i"] == ref else m["i"]
        on_base = model.slave.get(o) == base_master or o == base_master
        key = (on_base, m["E"] * m["I"])
        if best is None or key > best[0]:
            best = (key, m, o)
    return best[1], best[2]


def pods(model, props=None, base_body=None):
    if base_body is None:
        base_body = max(model.bodies, key=lambda b: b["mass"])["name"]
    b = model.body_by_name[base_body]; bm = b["master"]; bd = F.body_dofs(model, bm)
    K, _ = model.assemble(); Kr = model.T.T @ K @ model.T; Mr = model.mass_matrix()
    d = np.diag(Kr); free = [i for i in np.where(d > 1e-9 * d.max())[0] if i not in bd]
    Kf, Mf = Kr[np.ix_(free, free)], Mr[np.ix_(free, free)]
    from scipy.linalg import eigh, cho_factor, cho_solve
    w, Vh = eigh(Kf, Mf); fh = np.sqrt(np.clip(w, 0, None)) * 1000.0 / (2 * np.pi)
    tot = np.einsum("ij,ij->j", Vh, Mf @ Vh)
    pos = {dd: i for i, dd in enumerate(free)}
    cf = cho_factor(Kf + 1e-12 * np.eye(len(free)))
    out = []
    for p in model.pods:
        ref = int(p["node"]); x0 = model.X[ref]; ax = _unit(p.get("axis", [0, 0, 1.0]))
        arm, far = _arm_of(model, ref, bm)
        a3 = _unit(model.X[far] - x0)                      # along the arm, pod to core
        ah = _unit(a3 - (a3 @ ax) * ax)                      # its plan direction
        lat = _unit(np.cross(ax, ah))                        # across the arm, horizontal
        hub = None
        if props:
            pr = min(props, key=lambda q: np.linalg.norm(np.asarray(q["centre"], float)[:2] - x0[:2]))
            hub = float((np.asarray(pr["centre"], float) - x0) @ ax)

        def solve(fvec, mvec):
            Ff = np.zeros(6 * model.n); Ff[6 * ref:6 * ref + 3] = fvec; Ff[6 * ref + 3:6 * ref + 6] = mvec
            Fr = model.T.T @ Ff; ur = np.zeros(model.nr); ur[free] = cho_solve(cf, Fr[free])
            uu = (model.T @ ur).reshape(model.n, 6)
            return uu[ref, :3], uu[ref, 3:]
        res = dict(name=p["name"], node=model.node_names[ref], arm=arm["name"], arm_dir=[round(float(v), 3) for v in a3])
        u, t = solve(lat, np.zeros(3)); res["lateral_N_per_mm"] = round(1.0 / max(u @ lat, 1e-12), 1)
        u, t = solve(ax, np.zeros(3)); res["vertical_N_per_mm"] = round(1.0 / max(u @ ax, 1e-12), 1)
        u, t = solve(ah, np.zeros(3)); res["along_arm_N_per_mm"] = round(1.0 / max(u @ ah, 1e-12), 1)
        u, t = solve(np.zeros(3), a3); res["torsion_arm_axis_Nm_per_rad"] = round(1e-3 / max(t @ a3, 1e-15), 2)
        u, t = solve(np.zeros(3), ax); res["torsion_motor_axis_Nm_per_rad"] = round(1e-3 / max(t @ ax, 1e-15), 2)
        if hub is not None:                                  # a lateral force at the hub: the node's force plus its moment
            r = hub * ax; mvec = np.cross(r, lat)
            u, t = solve(lat, mvec); uh = u + np.cross(t, r)
            res["hub_height_mm"] = round(hub, 1); res["hub_lateral_N_per_mm"] = round(1.0 / max(uh @ lat, 1e-12), 1)
        # first base-held mode with the pod in it
        dofs = [pos[x] for x in range(model.col[ref], model.col[ref] + 6) if x in pos] if ref in model.col else []
        if dofs:
            part = np.einsum("ij,ij->j", Vh[dofs], Mf[np.ix_(dofs, dofs)] @ Vh[dofs]) / np.maximum(tot, 1e-30)
            hit = [i for i in range(len(fh)) if part[i] >= FRAC]
            if hit:
                res["first_pod_mode_hz"] = round(float(fh[hit[0]]), 1); res["pod_ke_fraction"] = round(float(part[hit[0]]), 3)
                v = Vh[dofs, hit[0]]; tr = v[:3]
                res["mode_shape"] = dict(lateral=round(float(abs(tr @ lat)), 3), vertical=round(float(abs(tr @ ax)), 3),
                                         along_arm=round(float(abs(tr @ ah)), 3))
        # members at the pod: angles and sides
        mem = []
        for m in model.members:
            if ref not in (m["i"], m["j"]):
                continue
            o = m["j"] if m["i"] == ref else m["i"]
            dv = _unit(model.X[o] - x0)
            mem.append(dict(member=m["name"], section=m["section"], dir=dv, lateral=float(dv @ lat)))
        angs = []
        for i in range(len(mem)):
            for j in range(i + 1, len(mem)):
                c = float(np.clip(mem[i]["dir"] @ mem[j]["dir"], -1, 1))
                angs.append((math.degrees(math.acos(c)), mem[i]["member"], mem[j]["member"]))
        angs.sort()
        res["members"] = [dict(member=m["member"], section=m["section"], lateral_share=round(m["lateral"], 2)) for m in mem]
        res["min_angle_deg"] = round(angs[0][0], 1) if angs else None
        res["min_angle_pair"] = [angs[0][1], angs[0][2]] if angs else None
        sides = [m["lateral"] for m in mem if m["member"] != arm["name"]]
        res["braced_both_sides"] = bool(any(s > 0.17 for s in sides) and any(s < -0.17 for s in sides))   # 10 deg out of the arm's plane
        out.append(res)
    keys = ["lateral_N_per_mm", "vertical_N_per_mm", "along_arm_N_per_mm", "torsion_arm_axis_Nm_per_rad",
            "torsion_motor_axis_Nm_per_rad", "hub_lateral_N_per_mm", "first_pod_mode_hz", "min_angle_deg"]
    worst = {k: min((r[k] for r in out if r.get(k) is not None), default=None) for k in keys}
    return dict(base_body=base_body, tag="E", note="base body held; frame model on C geometry, E masses",
                min_over_pods=worst, all_braced_both_sides=all(r["braced_both_sides"] for r in out), pods=out)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("frame"); ap.add_argument("--assembly"); ap.add_argument("--out")
    a = ap.parse_args()
    model = F.Model(json.load(open(a.frame)), layers=False)
    props = json.load(open(a.assembly)).get("props") if a.assembly else None
    res = pods(model, props)
    res["frame"] = os.path.relpath(os.path.abspath(a.frame))
    if a.out:
        json.dump(res, open(a.out, "w"), indent=1)
    for r in res["pods"]:
        print(f"{r['name']:<24} lat {r['lateral_N_per_mm']:>8} vert {r['vertical_N_per_mm']:>8} arm {r['along_arm_N_per_mm']:>8} N/mm, "
              f"tors arm {r['torsion_arm_axis_Nm_per_rad']:>7} motor {r['torsion_motor_axis_Nm_per_rad']:>7} N m/rad, "
              f"hub lat {r.get('hub_lateral_N_per_mm')} N/mm, mode {r.get('first_pod_mode_hz')} Hz, min angle {r['min_angle_deg']} deg "
              f"({'/'.join(r['min_angle_pair'] or [])}), both sides {r['braced_both_sides']}")
    print("min over pods:", res["min_over_pods"])
    return res


if __name__ == "__main__":
    main()
