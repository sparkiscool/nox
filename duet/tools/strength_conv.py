"""Grid convergence of the as-built strength rating (topo/build.py strength) and every candidate measure in one job (5 Dec: the
peak element-centre index does not converge; T2's drawn node read 0.78 / 2.71 / 3.18 / 3.99 at h 1.4 / 1.2 / 1.0 / 0.8).

One node (node_req_check's setup: setup.json cases_all) or one part (topo_rate's: the pass setup, its cases) is rated at each h
of --hs, with each element of --elements (q1 the trilinear brick, im with incompatible modes), on the same cases: at the first h
every case is rated and each family's worst case under each key measure is kept (at most --max-cases), then only those. Every
measure of MEASURES is written for every (h, element, case) to <out>/conv.json after each grid, so a job cut short still reports.
Fine grids solve with multigrid PCG (tolerance 1e-7) where the direct factor would not fit.

    python3 duet/tools/strength_conv.py --kind node --setup duet/overseer/topo/rq_drawn_Bx.cf.L_T7_T0/B0 --out <dir>
    python3 duet/tools/strength_conv.py --kind part --setup duet/overseer/topo/pass5/pod1 --mesh <run>/pod1.stl --out <dir>
Numbers F (the voxel model)."""
import os
import re
import sys
import json
import time
import argparse
import resource
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, "duet")); sys.path.insert(0, ROOT)

MEASURES = (["peak", "peak_sub", "skin1"] + [f"pm:{d}" for d in (0.25, 0.4, 0.5, 0.6, 0.75, 1.0)]
            + [f"vm:{r}" for r in (0.5, 0.77, 1.0, 1.54, 2.0, 3.0)] + ["vmc:1.54", "vmc:2.0"]
            + [f"hsv:{v}" for v in (0.1, 0.5, 1.0, 2.0)] + ["pct:99", "pct:99.9"])
KEY = ("peak", "vm:1.54", "pm:0.5", "hsv:1.0")
FAC = re.compile(r"\[x([0-9.]+), limit ([0-9.]+)\]")
T0 = time.time()


def say(*a):
    print(f"[conv {time.time() - T0:7.0f} s]", *a, flush=True)


def fac_lim(name):
    m = FAC.search(name or "")
    return (float(m.group(1)), float(m.group(2))) if m else (1.0, 1.0)


def family(name):
    n = (name or "").split(" ")[0]
    if n == "hit" and " -z " in name or n == "hit" and " +z " in name:
        return "hit_z"
    return n


def make_setup(kind, sd, mesh_path):
    """-> (js, cases, setup(h, names)), the setup the rating tool builds (node_req_check or topo_rate), with only the named cases"""
    from duet.scout.topo_run import load_man
    from topo import Part
    js = json.load(open(os.path.join(sd, "setup.json")))
    regs = {nm: load_man(os.path.join(sd, fn)) for nm, fn in js["regions"].items()}
    drawn, cuts = (load_man(os.path.join(sd, f"{k}.stl")) for k in ("drawn", "cuts"))
    if kind == "node":
        allc = js.get("cases_all") or js["cases"]
        env = load_man(os.path.join(sd, "env.stl"))
    else:
        allc = js["cases"]
        env = load_man(mesh_path) + drawn

    def setup(h, names=None):
        p = Part(js["key"], h, drawn, cuts, env, build="+z", material=js["material"], log=lambda *_: None)
        p.support("default", regs[js["support"]])
        if kind == "part":
            for nm, lst in (js.get("supports_extra") or {}).items():
                r = None
                for q in lst:
                    r = regs[q] if r is None else r + regs[q]
                p.support(nm, r)
        for c in allc:
            if names is not None and c["name"] not in names:
                continue
            pcs = [(regs[nm], tuple(F)) for nm, F in c["pieces"]]
            if pcs:
                p.load_multi(c["name"], pcs, cls=c["cls"], support=c["support"], accel=c["accel"])
            elif c.get("accel"):
                p.accel_case(c["name"], c["accel"], cls=c["cls"], support=c["support"])
        return p
    return js, allc, setup


def layout_for(p, kind, mesh_path, drawn_path):
    """the rating tools' Layout (drawn_strength / topo_rate.rate), its full-solid reference solve skipped (strength does not
    use it) and its solver multigrid (no factor held)"""
    from topo import Layout, Settings
    from topo import layout as LY
    from topo.layout import gate_member_mm
    from dataclasses import replace
    if not getattr(LY._LayoutCore, "_conv_patched", False):
        LY._LayoutCore._compliance = lambda self, x, need_grad=False: (np.ones(len(self.cases)), None)
        LY._LayoutCore._conv_patched = True
    os.environ["NOX_TOPO_BACKEND"] = "mg"
    s = Settings(audit="off", backend="mg", reach_check="off")
    s = replace(s, min_member_mm=round(gate_member_mm(p, s.min_member_mm, log=lambda *_: None), 2))
    if kind == "node":
        gen = 1.0
    else:
        import trimesh
        gen = max(0.01, 0.5 * max(0.0, (trimesh.load(mesh_path, force="mesh").volume
                                        - trimesh.load(drawn_path, force="mesh").volume) / 1000.0))
    return Layout(p, gen_cm3=gen, settings=s, log=lambda *_: None)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--kind", choices=("node", "part"), required=True)
    ap.add_argument("--setup", required=True)
    ap.add_argument("--mesh", default="", help="the rated mesh in the setup's frame (default orig.stl)")
    ap.add_argument("--drone", default="", help="a node's mesh in the drone frame (node_req_check --drone)")
    ap.add_argument("--hs", default="1.0,1.4,1.2,0.8,0.67,0.57,0.5,0.44,0.4")
    ap.add_argument("--elements", default="q1,im")
    ap.add_argument("--sub", type=int, default=2)
    ap.add_argument("--max-cases", type=int, default=8)
    ap.add_argument("--minutes", type=float, default=330.0)
    ap.add_argument("--mem-gb", type=float, default=30.0, help="the direct factor while its estimate (E) is under 0.6 x this "
                    "(the runner: 16 GB + 16 GB swap); multigrid above it (slow on a mostly void box)")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    os.chdir(ROOT)
    import trimesh
    from topo.build import strength_solve, field_measures, _SubGrid
    sd = a.setup if os.path.isabs(a.setup) else os.path.join(ROOT, a.setup)
    os.makedirs(a.out, exist_ok=True)
    mesh = a.mesh or os.path.join(sd, "orig.stl")
    if a.drone:
        js0 = json.load(open(os.path.join(sd, "setup.json")))
        t = trimesh.load(a.drone, force="mesh")
        T = np.eye(4); T[:3, :3] = np.asarray(js0["R_drone_to_print"], float); t.apply_transform(T)
        mesh = os.path.join("/tmp", f"conv_rated_{os.getpid()}.stl"); t.export(mesh)
    js, allc, setup = make_setup(a.kind, sd, mesh)
    pm = trimesh.load(mesh, force="mesh")
    hs = [float(x) for x in a.hs.split(",")]
    els = a.elements.split(",")
    oj = os.path.join(a.out, "conv.json")
    R = json.load(open(oj)) if os.path.exists(oj) else {}
    R.update(kind=a.kind, setup=os.path.relpath(sd, ROOT), mesh=a.drone or a.mesh or "orig.stl", measures=list(MEASURES),
             material=js["material"], sub=a.sub)
    R.setdefault("grids", {})

    def save():
        json.dump(R, open(oj + ".tmp", "w"), indent=1, default=float)
        os.replace(oj + ".tmp", oj)

    def rate(h, el, names):
        t1 = time.time()
        p = setup(h, names)
        L = layout_for(p, a.kind, mesh, os.path.join(sd, "drawn.stl"))
        ncell = int(p.nel)
        S = strength_solve(L, part_mesh=pm, log=say, element=el, backend="auto", mg_tol=1e-7, mem_gb=a.mem_gb)
        if S.get("fail"):
            return dict(fail=S["fail"])
        G = _SubGrid(S["part"], a.sub, S["A"])
        rows = {}
        for q, c in enumerate(S["real"]):
            if c.cls is None:
                continue
            ms = field_measures(S, q, MEASURES, sub=a.sub, G=G)
            fac, lim = fac_lim(c.name)
            rows[c.name] = {m: (None if v[0] is None else round(max(v[0], v[1] or 0.0) / fac, 4)) for m, v in ms.items()}
            rows[c.name]["_at_peak"] = ms["peak"][2]
            rows[c.name]["_at_vm1.54"] = ms["vm:1.54"][2]
            rows[c.name]["_limit"] = lim
        out = dict(rows=rows, cells=ncell, dofs=S["dofs"], backend=S["backend"], s=round(time.time() - t1, 1),
                   rss_gb=round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1e6, 2),
                   pet_mm3=round(float(S["pet"].sum()) * h ** 3, 1))
        st = S["sol"].stats
        if st:
            out["mg_its"] = [int(x[1]) for x in st]
        return out

    # the cases: at the first h, every case; per family the worst under each key measure
    names = R.get("cases")
    if names is None:
        h0 = hs[0]
        say(f"case pick at h {h0} on {len(allc)} cases")
        r0 = rate(h0, "q1", None)
        if r0.get("fail"):
            R["fail"] = r0["fail"]; save(); raise SystemExit(r0["fail"])
        R["grids"].setdefault(f"{h0:g}", {})["q1"] = r0
        pick = []
        for m in KEY:
            best = {}
            for nm, r in r0["rows"].items():
                f = family(nm)
                if r[m] is not None and (f not in best or r[m] > r0["rows"][best[f]][m]):
                    best[f] = nm
            for f, nm in sorted(best.items(), key=lambda kv: -r0["rows"][kv[1]][m]):
                if nm not in pick:
                    pick.append(nm)
        # the governing families first: handling, landing, hit, then the rest; at most max_cases
        order = sorted(pick, key=lambda nm: -max((r0["rows"][nm][m] or 0) / fac_lim(nm)[1] for m in KEY))
        names = order[:a.max_cases]
        R["cases"] = names
        R["cases_all_n"] = len(r0["rows"])
        save()
        say("cases:", names)
    for h in hs:
        for el in els:
            gk = R["grids"].setdefault(f"{h:g}", {})
            if el in gk and all(nm in gk[el].get("rows", {}) for nm in names):
                continue
            left = a.minutes * 60 - (time.time() - T0)
            if left < 600:
                R["stopped"] = f"time: {left:.0f} s left before h {h} {el}"; save(); say(R["stopped"]); return
            say(f"h {h} {el}")
            try:
                gk[el] = rate(h, el, set(names))
            except MemoryError as e:
                gk[el] = dict(fail=f"memory: {e}")
            say(json.dumps({k: v for k, v in gk[el].items() if k != "rows"}))
            for nm in names:
                r = gk[el].get("rows", {}).get(nm)
                if r:
                    say(f"  {nm[:60]}: " + ", ".join(f"{m} {r[m]}" for m in ("peak", "peak_sub", "pm:0.5", "vm:1.54", "hsv:1.0")))
            save()
    R["done"] = True
    save()
    say("done")


if __name__ == "__main__":
    main()
