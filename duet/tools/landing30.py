"""The assembled landing at the requirement's height (the coordinator, 5 Dec: a 30 cm drop at tilt 0, 15 and 30 deg, azimuth every
45 deg; no 35 g corner hits; the dynamic model, landing_model v2, the calibrated one): every case dropped once from 30 cm in v2's
dynamic solve (Dyn, dt 0.05, the CAP_V2 capacities with the print layers), the peak utilisation of every check over each drop.
Cases: flat; tilts 15, 20 (v2's own) and 30 at 8 azimuths; one foot first at 30 deg toward each landing node (v2's); the one-node
corners left out. Passes when every case's peak is under 1. Also each socket's peak pull, side and moment utilisation over all
the drops (the bond a socket needs at 30 cm: depth x max(pull, side, sqrt(moment))). Every number F.
    python3 duet/tools/landing30.py <frame.json> <assembly.json> [--h 30] [--out out.json]
"""
import os, sys, json, math, time, argparse
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, "duet", "tests")); sys.path.insert(0, os.path.join(ROOT, "duet")); sys.path.insert(0, ROOT)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("frame"); ap.add_argument("assembly")
    ap.add_argument("--h", type=float, default=30.0)
    ap.add_argument("--out", default="")
    a = ap.parse_args()
    import landing as LDG
    import landing_model as LM
    t0 = time.time()
    M = LDG.model(a.frame, a.assembly, 1.0)
    caps = LM.Caps(M, LM.capset(**LM.CAP_V2))
    D = LM.Dyn(M, dt=0.05)
    cases = (LM.case_set(M, tilt=15.0, foot_tilt=30.0, corners=False, flat=True)
             + LM.case_set(M, tilt=20.0, foot_tilt=0, corners=False, flat=False)
             + LM.case_set(M, tilt=30.0, foot_tilt=0, corners=False, flat=False))
    v = math.sqrt(2.0 * LM.G * a.h / 100.0)
    nm = len(M.members)
    peak = np.zeros((nm, 6)); peak_case = [[""] * 6 for _ in range(nm)]
    rows = []
    for c in cases:
        H = D.run(c["d"], v)
        raw = LM.raw_loads(M, H["f"])
        U = LM.utils(M, caps, raw, H["buck"])
        u, chk, wh, _ = LM.dyn_peak(M, H, caps)
        mx = U[..., 0:6].max(axis=0)                          # (nm, 6): pull i, j, side i, j, moment i, j
        for k in np.argwhere(mx > peak):
            peak_case[k[0]][k[1]] = c["name"]
        peak = np.maximum(peak, mx)
        rows.append(dict(case=c["name"], kind=c.get("kind_l"), u=round(float(u), 3), check=chk, where=str(wh)[:60],
                         decel_g=round(float(np.max(H["Fb"]) / (M.total_mass * LM.G_MM)), 1)))
        print(f"  {c['name'][:48]:48s} u {u:.3f} {chk} {str(wh)[:30]}", flush=True)
    socks = []
    for k, m in enumerate(M.members):
        for e in range(2):
            sk = m["sock"][e]
            if not sk:
                continue
            pu, su, mu = peak[k, e], peak[k, 2 + e], peak[k, 4 + e]
            need = max(pu, su, math.sqrt(max(mu, 0.0)))
            socks.append(dict(member=m["name"], end="ij"[e], node=M.node_names[int(m["i"] if e == 0 else m["j"])],
                              body=sk.get("printed_body"), depth_mm=float(sk["depth_mm"]), d_mm=float(m["dout"]),
                              u_pull=round(float(pu), 3), u_side=round(float(su), 3), u_moment=round(float(mu), 3),
                              k_need=round(float(need), 3), case=peak_case[k][[0, 2, 4][int(np.argmax([pu, su, math.sqrt(max(mu, 0))]))] + e]))
    w = max(rows, key=lambda r: r["u"])
    summ = dict(model=f"v2 dyn at {a.h:g} cm, no corners", h_cm=a.h, worst_u=w["u"], worst_case=w["case"],
                worst_fail=f"{w['check']}: {w['where']}", passes=bool(w["u"] < 1.0), n_cases=len(rows),
                sockets_over_1=[s["member"] + "@" + s["node"] for s in socks if s["k_need"] >= 1.0], tag="F",
                s=round(time.time() - t0))
    out = dict(mass_g=round(float(M.total_mass), 1), summary=summ, cases=rows, sockets=sorted(socks, key=lambda s: -s["k_need"]),
               frame=a.frame)
    if a.out:
        json.dump(out, open(a.out, "w"), indent=1, default=float)
    print(f"landing at {a.h:g} cm (v2 dyn, F, {len(rows)} cases, no corners): worst u {w['u']} ({w['case']}; {w['check']} "
          f"{w['where'][:40]}) -> {'PASS' if summ['passes'] else 'FAIL'}; {summ['s']} s", flush=True)


if __name__ == "__main__":
    main()
