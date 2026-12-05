"""Rate a built Overseer part on its setup's cases on a fine grid (pass5, Spark 5 Dec: a hard pass / fail on the requirement,
duet/overseer/req_loads.py): the engine's as-built strength (topo.build.strength: voxel FE, PCTG, print layers, knockdown 0.85, the
load classes) on the part's own cells only (the room is the part itself, so a 1.0 grid, two cells across a 2.0 wall, fits the box).
Each case's loads went in at x 1 / its limit (topo_prep --req), so the part passes when every case reads 1.0 or under; the as-built
index of a case is its reading / that factor.

    python3 duet/overseer/topo_rate.py <part> --pass pass5 [--h 1.0] [--mesh <run>/<part>.stl] [--tag drawn] [--backend auto]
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


def rate(sd, mesh_path, h, backend="auto", log=print, loads_in=False, mem_gb=4.0):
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
    from topo import layout as LY
    os.environ["NOX_TOPO_BACKEND"] = backend
    orig_solver, orig_ly = B.Solver, LY.Solver

    def solver(*a, **k):        # the layout's reference solve and the strength solve: direct while its estimate is under 0.6 x
        k["backend"] = backend; k["mem_gb"] = mem_gb   # mem_gb (E), else mg (mg alone on pod 2's mostly void box: over 20 min)
        return orig_solver(*a, **k)
    B.Solver = solver; LY.Solver = solver
    # reach_check off: the reachability check is the setup's (can the room join every drawn body at the least member), not the
    # rating's; on a built part whose link is under 3.2 mm it stopped the rating (5 Dec, pass6 head g100 / g160: ReachabilityError)
    s = Settings(audit="off", backend=backend, reach_check="off")
    s = replace(s, min_member_mm=round(gate_member_mm(p, s.min_member_mm, log=lambda *_: None), 2))
    # a built part split from its support: the layout leaves out what no support reaches (floating_cells), so the rating would read
    # the support's piece alone, and the mass target over the few design cells left gave volfrac 578 to 740 (5 Dec, pass6 carrier:
    # sock KB--B3 on a 3.2 cm3 piece, 96 % of the part joined to no support). Rated a FAIL with the share instead (DEFAULT: over
    # FLOAT_MAX of the part's cells; alternative: rate the supported piece alone)
    sp = split_share(p, LY)
    if sp["share"] > FLOAT_MAX:
        B.Solver = orig_solver; LY.Solver = orig_ly
        fail = (f"split: {sp['floating_cm3']:.2f} of {sp['active_cm3']:.2f} cm3 ({100 * sp['share']:.0f} %) of the part is joined to no "
                f"support at h {h}; the support's piece is {sp['support_cm3']:.2f} cm3 at {sp['support_at']} (a built part in "
                f"{sp['bodies']} pieces)")
        log("RATE " + fail)
        return dict(worst=None, worst_case=None, worst_at=None, fail=fail, passed=False, rows=[], h=h, hot="not rated (split)",
                    cells=int(p.nel), split=sp, measure=getattr(s, "strength_measure", None))
    free_cm3 = max(0.0, float((part_m - drawn).volume()) / 1000.0)      # the layout's mass target only sizes its field (the
    gen = min(0.5 * free_cm3, 0.45 * sp["design_cm3"])                    # rating reads the mesh): half the free part, under the
    L = Layout(p, gen_cm3=max(0.01, gen), settings=s, log=lambda *_: None)   # design cells the support reaches (volfrac < 1)
    L.fe_solver = None                         # its factor is not needed again (strength sets up its own)
    import gc; gc.collect()
    pm = trimesh.load(mesh_path, force="mesh")
    st = B.strength(L, part_mesh=pm, log=log)
    hot = "loads and supports out"
    if loads_in or (st.get("fail") or "").startswith("no built cell away"):
        # a part that is all interface (the motor plate: its motor skin and screw bosses are 91 % of it) has no cell away from its
        # loaded regions, so the engine rates nothing: rated with the loaded regions' nodes in (their loads are spread over the
        # region's skin, not points), the support's nodes still out (DEFAULT; alternative: no rating, the part stays drawn)
        for c in L.cases:
            if not c.tie:
                c.nodes = None
        st = B.strength(L, part_mesh=pm, log=log)
        hot = "loaded regions in, supports out"
    B.Solver = orig_solver; LY.Solver = orig_ly
    rows = []
    for r in st.get("rows", []):
        m = FAC.search(r.get("case") or "")
        fac, lim = (float(m.group(1)), float(m.group(2))) if m else (1.0, 1.0)
        idx = max(float(r.get("inlayer") or 0.0), float(r.get("across") or 0.0))
        rows.append(dict(case=r.get("case"), inlayer=r.get("inlayer"), across=r.get("across"), reading=round(idx, 3),
                         as_built=round(idx / fac, 3), limit=lim, ok=bool(idx <= 1.0 + 1e-9)))
    worst = st.get("worst")
    return dict(worst=worst, worst_case=st.get("worst_case"), worst_at=st.get("worst_at"), fail=st.get("fail"),
                passed=bool(worst is not None and worst <= 1.0 + 1e-9 and not st.get("fail")), rows=rows, h=h, hot=hot,
                cells=int(p.nel) if hasattr(p, "nel") else None, split=sp, measure=getattr(s, "strength_measure", None))


FLOAT_MAX = 0.02            # DEFAULT: a part with over 2 % of its cells joined to no support at the rating's h is rated split


def split_share(p, LY):
    """How much of the voxelised part (drawn + built) no support reaches, as the layout's floating_cells counts it, and the support's
    piece: volume and centre (setup frame)."""
    from scipy import ndimage as ndi
    h = p.h
    fixed_n = np.zeros(p.nshape, bool)
    for fx in p.supports.values():
        fixed_n |= fx.any(1).reshape(p.nshape)
    act = (~p.void).reshape(p.shape)
    fl = LY.floating_cells(act, fixed_n)
    lab, n = ndi.label(act, LY.S6)
    nx, ny, nz = act.shape
    touch = np.zeros(act.shape, bool)
    for di in (0, 1):
        for dj in (0, 1):
            for dk in (0, 1):
                touch |= fixed_n[di:di + nx, dj:dj + ny, dk:dk + nz]
    held = np.unique(lab[touch & act])
    held = held[held > 0]
    sup = np.isin(lab, held)
    v = h ** 3 / 1000.0
    at = (np.round((np.argwhere(sup).mean(0) + 0.5) * h + np.asarray(p.origin), 1).tolist() if sup.any() else None)
    return dict(share=round(float(fl.sum()) / max(1, int(act.sum())), 4), floating_cm3=round(float(fl.sum()) * v, 2),
                active_cm3=round(float(act.sum()) * v, 2), support_cm3=round(float(sup.sum()) * v, 2), support_at=at, bodies=int(n),
                design_cm3=round(float((p.design.reshape(p.shape) & ~fl).sum()) * v, 2))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("part")
    ap.add_argument("--pass", dest="pas", default="pass5")
    ap.add_argument("--h", type=float, default=1.0)
    ap.add_argument("--mesh", help="a run's <part>.stl, in the setup's frame (default the drawn part, orig.stl); a <part>_print.stl "
                    "(shifted onto the bed) is read from its sibling <part>.stl")
    ap.add_argument("--tag", default="drawn")
    ap.add_argument("--backend", default="auto", help="auto: direct under 2.4 GB (E), else mg (mg alone took 20 min on pod 2)")
    ap.add_argument("--loads-in", action="store_true", help="rate the loaded regions' cells too (always, when nothing else is rated)")
    ap.add_argument("--mem-gb", type=float, default=4.0, help="the direct solver's memory budget (4 on the shared box; 12 on a 16 GB "
                    "GitHub runner, one job each)")
    ap.add_argument("--copy-to", help="also write the rating to this file (a GitHub job's out folder, so the artifact carries it)")
    a = ap.parse_args()
    sd = os.path.join(HERE, "topo", a.pas, a.part)
    mesh = a.mesh or os.path.join(sd, "orig.stl")
    if mesh.endswith("_print.stl"):          # the print file is the setup-frame mesh moved onto the bed: rate its unmoved sibling
        sib = mesh[:-len("_print.stl")] + ".stl"
        if not os.path.exists(sib):
            sys.exit(f"{mesh}: rate the run's {os.path.basename(sib)} (the setup's frame); it is not there")
        mesh = sib
    t0 = time.time()
    res = rate(sd, mesh, a.h, a.backend, loads_in=a.loads_in, mem_gb=a.mem_gb)
    t = trimesh.load(mesh, force="mesh")
    res.update(part=a.part, pas=a.pas, tag=a.tag, mesh=os.path.relpath(mesh, ROOT), volume_mm3=round(float(t.volume), 1),
               s=round(time.time() - t0, 1), peak_rss_gb=round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1e6, 2),
               backend=a.backend)
    od = os.path.join(HERE, "topo_rates", a.part); os.makedirs(od, exist_ok=True)
    json.dump(res, open(os.path.join(od, f"{a.pas}_{a.tag}.json"), "w"), indent=1, default=str)
    if a.copy_to:
        json.dump(res, open(a.copy_to, "w"), indent=1, default=str)
    fam = {}
    for r in res["rows"]:
        k = (r["case"] or "").split(" ")[0]
        if k not in fam or r["reading"] > fam[k]["reading"]:
            fam[k] = r
    print(f"RATE {a.part} {a.tag} h {a.h}: worst reading {res['worst']} ({'PASS' if res['passed'] else 'FAIL'}) in {res['worst_case']}; "
          + "; ".join(f"{k} as-built {v['as_built']} (limit {v['limit']:g})" for k, v in fam.items())
          + f"; {res['hot']}; {res['s']} s, {res['peak_rss_gb']} GB", flush=True)


if __name__ == "__main__":
    main()
