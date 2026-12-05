"""Rate a built Overseer part on its setup's cases on a fine grid (pass5, Spark 5 Dec: a hard pass / fail on the requirement,
duet/overseer/req_loads.py): the engine's as-built strength (topo.build.strength: voxel FE, PCTG, print layers, knockdown 0.85, the
load classes) on the part's own cells only (the room is the part itself, so a 1.0 grid, two cells across a 2.0 wall, fits the box).
Each case's loads went in at x 1 / its limit (topo_prep --req), so the part passes when every case reads 1.0 or under; the as-built
index of a case is its reading / that factor.

    python3 duet/overseer/topo_rate.py <part> --pass pass5 [--h 1.0] [--mesh <print-frame stl>] [--tag drawn] [--backend mg]
      -> duet/overseer/topo_rates/<part>/<pass>_<tag>.json
"""
import os
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")
import re, sys, json, time, argparse, resource
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
DUET = os.path.dirname(HERE)
ROOT = os.path.dirname(DUET)
sys.path.insert(0, DUET)
sys.path.insert(0, ROOT)
import trimesh                           # noqa: E402
from duet.scout.topo_run import load_man  # noqa: E402  (read only)

FAC = re.compile(r"\[x([0-9.]+), limit ([0-9.]+)\]")


def rate(sd, mesh_path, h, backend="mg", log=print):
    from topo import Part, Layout, Settings
    from topo import build as B
    from topo import fem as FE
    from topo.layout import gate_member_mm
    from dataclasses import replace
    js = json.load(open(os.path.join(sd, "setup.json")))
    drawn, cuts = (load_man(os.path.join(sd, f"{k}.stl")) for k in ("drawn", "cuts"))
    part_m = load_man(mesh_path)
    regs = {nm: load_man(os.path.join(sd, fn)) for nm, fn in js["regions"].items()}
    p = Part(js["key"], h, drawn, cuts, part_m + drawn, build="+z", material=js["material"], log=log)
    p.support("default", regs[js["support"]])
    for nm, lst in (js.get("supports_extra") or {}).items():
        r = None
        for q in lst:
            r = regs[q] if r is None else r + regs[q]
        p.support(nm, r)
    for c in js["cases"]:
        pcs = [(regs[nm], tuple(F)) for nm, F in c["pieces"]]
        if pcs:
            p.load_multi(c["name"], pcs, cls=c["cls"], support=c["support"], accel=c["accel"])
        else:
            p.accel_case(c["name"], c["accel"], cls=c["cls"], support=c["support"])
    os.environ["NOX_TOPO_BACKEND"] = backend
    orig_solver = B.Solver

    def solver(*a, **k):
        k["backend"] = backend
        return orig_solver(*a, **k)
    B.Solver = solver
    s = Settings(audit="off", backend=backend)
    s = replace(s, min_member_mm=round(gate_member_mm(p, s.min_member_mm, log=lambda *_: None), 2))
    L = Layout(p, gen_cm3=max(0.05, 0.5 * float(part_m.volume()) / 1000.0), settings=s, log=lambda *_: None)
    st = B.strength(L, part_mesh=trimesh.load(mesh_path, force="mesh"), log=log)
    B.Solver = orig_solver
    rows = []
    for r in st.get("rows", []):
        m = FAC.search(r.get("case") or "")
        fac, lim = (float(m.group(1)), float(m.group(2))) if m else (1.0, 1.0)
        idx = max(float(r.get("inlayer") or 0.0), float(r.get("across") or 0.0))
        rows.append(dict(case=r.get("case"), inlayer=r.get("inlayer"), across=r.get("across"), reading=round(idx, 3),
                         as_built=round(idx / fac, 3), limit=lim, ok=bool(idx <= 1.0 + 1e-9)))
    worst = st.get("worst")
    return dict(worst=worst, worst_case=st.get("worst_case"), worst_at=st.get("worst_at"), fail=st.get("fail"),
                passed=bool(worst is not None and worst <= 1.0 + 1e-9 and not st.get("fail")), rows=rows, h=h,
                cells=int(p.nel) if hasattr(p, "nel") else None)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("part")
    ap.add_argument("--pass", dest="pas", default="pass5")
    ap.add_argument("--h", type=float, default=1.0)
    ap.add_argument("--mesh", help="a print-frame STL (default the drawn part, orig.stl)")
    ap.add_argument("--tag", default="drawn")
    ap.add_argument("--backend", default="mg")
    a = ap.parse_args()
    sd = os.path.join(HERE, "topo", a.pas, a.part)
    mesh = a.mesh or os.path.join(sd, "orig.stl")
    t0 = time.time()
    res = rate(sd, mesh, a.h, a.backend)
    t = trimesh.load(mesh, force="mesh")
    res.update(part=a.part, pas=a.pas, tag=a.tag, mesh=os.path.relpath(mesh, ROOT), volume_mm3=round(float(t.volume), 1),
               s=round(time.time() - t0, 1), peak_rss_gb=round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1e6, 2),
               backend=a.backend)
    od = os.path.join(HERE, "topo_rates", a.part); os.makedirs(od, exist_ok=True)
    json.dump(res, open(os.path.join(od, f"{a.pas}_{a.tag}.json"), "w"), indent=1, default=str)
    fam = {}
    for r in res["rows"]:
        k = (r["case"] or "").split(" ")[0]
        if k not in fam or r["reading"] > fam[k]["reading"]:
            fam[k] = r
    print(f"RATE {a.part} {a.tag} h {a.h}: worst reading {res['worst']} ({'PASS' if res['passed'] else 'FAIL'}) in {res['worst_case']}; "
          + "; ".join(f"{k} as-built {v['as_built']} (limit {v['limit']:g})" for k, v in fam.items())
          + f"; {res['s']} s, {res['peak_rss_gb']} GB", flush=True)


if __name__ == "__main__":
    main()
