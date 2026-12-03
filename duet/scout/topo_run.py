"""Run Spark's v2 topology engine (duet/topo, vendored read-only from noxen d9773ad) on one Duet Scout part from its setup
(duet/scout/topo/<pass>/<part>/, written by topo_prep.py), then gate and record it.

  python3 duet/scout/topo_run.py <part> --pass pass1 --smoke            # ~3 iterations a stage: s / iteration, peak memory, the drawn index
  python3 duet/scout/topo_run.py <part> --pass pass1 --time-limit 14000  # the full run -> runs/duet_scout_topo/<part>/<pass>/

After the engine: nox/solid_check.py on the exact file (the gate, erode 0.9) and again at erode 1.0 (no wall under 2.0 mm); the drawn
part's own strength on the same grid and cases (topo.build.strength on orig.stl); the print-pose STL (<part>_print.stl, build axis
+z, on the bed) and the drone-pose STL (<part>_drone.stl, R^T). result.json carries fmm_path (skfmm or the scipy fallback) and the
factor path (pardiso or splu). Acceptance (summary.json "accepted"): gate PASS on the exact file, no wall under 2.0, worst index no
worse than the drawn part's (or under 1 where the drawn part reads none).
"""
import os, sys, json, time, argparse, subprocess, hashlib
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
DUET = os.path.dirname(HERE)
ROOT = os.path.dirname(DUET)
sys.path.insert(0, DUET)                 # `topo` = duet/topo (v2), never nox/topo
import trimesh                           # noqa: E402
import manifold3d as mf                  # noqa: E402

# DEFAULT h (3 Dec, M7 smokes on this box, 3 runs sharing 4 cores, splu): h 0.8 read 25 s / it light and 75 s / it with the built hold on
# (41.7k dofs), mg at 0.8 12 s light; h 1.0 read 5.6 / 16.5 s (21.9k dofs). Each part's h keeps (room + drawn) / h^3 near 8k cells (M7 at
# 1.0) so a full pass-1 run fits by 13:30 UTC, clamped to 1.0 .. 2.5; the core takes 2.5 (860k mm3 of room) on its own lane.
# 09:20 (smokes on a box the other workers keep at a load of 6 on 4 cores): head at 1.6 read 40 s / it light and 125-180 held on 51k
# dofs, B3 at 1.8 30 / 92 on 33k; the direct solve grows ~ dofs^2, so the big ones go to multigrid and a coarser h (DEFAULT).
H_DEFAULT = dict(T0=1.25, T2=1.25, M1=1.1, M3=1.1, M7=1.0, B0=1.1, B1=1.5, B2=1.1, B3=2.0, B7=1.3, pod1=1.2, pod2=1.2,
                 core=2.5, head=2.0, cradle=1.4)   # core v2 (shell room, 147 cm3 design): 11.6k cells at 2.5
# 10:40: multigrid off again (DEFAULT direct): on these grids (odd sizes, one level) its CG hit 300 iterations with residuals up to
# 12 (B3 pass 1), 8.8 (B1 smoke), 5.0 (head), 2.3 (core), so those solves were wrong; direct splu is exact, B3 at h 2.0 is 24k dofs.
BACKEND = {}
# DEFAULT pass-1 time box (3 Dec): every part must end by 13:30 UTC on two or three shared cores, so each beta stage stops at 15
# iterations (engine default min 10 / max 35) and each held stage at 20 (default 50; the engine notes a held run needs ~15 more).
# A part whose field is still moving then is built as it stands and gated like any other; pass 2 lifts the caps where time allows.
PASS_CAPS = dict(min_stage=6, max_stage=15, hold_stage=20)
PART_CAPS = dict(core=dict(min_stage=10, max_stage=25, hold_stage=25))   # the core: pass 1 stopped at max_stage (it 60) unjoined (3 Dec)
NODE_H = 1.0
# g / cm3 of each part's manifest material (duet/lib/materials.py): the pods print in PCTG-CF, the rest in PCTG. The engine models every
# part as PCTG (its material table), the drawn part's index on the same grid alike, so the comparison holds; masses use the real material.
RHO = dict(pod1=1.28, pod2=1.28)


def load_man(path):
    t = trimesh.load(path, force="mesh")
    return mf.Manifold(mf.Mesh(vert_properties=np.asarray(t.vertices, np.float32), tri_verts=np.asarray(t.faces, np.uint32)))


def setup_hash(sd):
    hs = hashlib.sha256()
    for root, _, files in sorted(os.walk(sd)):
        for f in sorted(files):
            if f.endswith((".stl", ".json")) and f not in ("drawn_strength.json", "smoke.json"):
                hs.update(f.encode()); hs.update(open(os.path.join(root, f), "rb").read())
    return hs.hexdigest()[:12]


def make_setup(sd, log=print):
    from topo import Part
    js = json.load(open(os.path.join(sd, "setup.json")))
    drawn, cuts, env = (load_man(os.path.join(sd, f"{k}.stl")) for k in ("drawn", "cuts", "env"))
    regs = {nm: load_man(os.path.join(sd, fn)) for nm, fn in js["regions"].items()}

    def setup(h):
        p = Part(js["key"], h, drawn, cuts, env, build="+z", material=js["material"], log=log)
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
        return p
    return setup, js


def gate(path):
    out = {}
    for tag, er in (("gate", 0.9), ("wall2", 1.0)):
        r = subprocess.run([sys.executable, os.path.join(ROOT, "nox", "solid_check.py"), path, "--erode", str(er)],
                           capture_output=True, text=True, cwd=ROOT)
        out[tag] = dict(ok=r.returncode == 0, line=(r.stdout.strip().splitlines() or [r.stderr.strip()[-300:]])[-1][:600])
    return out


def drawn_strength(setup, h, gen, settings, orig, log):
    from topo import Layout
    from topo.build import strength
    from dataclasses import replace
    from topo.layout import gate_member_mm
    part = setup(h)
    s = replace(settings, min_member_mm=round(gate_member_mm(part, settings.min_member_mm, log=lambda *_: None), 2))
    L = Layout(part, gen_cm3=gen, settings=s, log=lambda *_: None)
    st = strength(L, part_mesh=trimesh.load(orig, force="mesh"), log=log)
    return dict(worst=st["worst"], worst_case=st["worst_case"], worst_at=st["worst_at"], fail=st.get("fail"),
                rows=[{k: r.get(k) for k in ("case", "inlayer", "across")} for r in st.get("rows", [])])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("part")
    ap.add_argument("--pass", dest="pas", default="pass1")
    ap.add_argument("--smoke", action="store_true")
    ap.add_argument("--h", type=float)
    ap.add_argument("--gen", type=float, help="generated volume, cm3 (default 0.9 x (drawn part - interfaces))")
    ap.add_argument("--time-limit", type=float, default=4 * 3600)
    ap.add_argument("--set", action="append", default=[])
    ap.add_argument("--tag", default="", help="suffix of the run folder (a variant of the same pass)")
    a = ap.parse_args()
    from topo import Settings, optimise
    from topo.run import parse_sets, Tee
    from topo import build as B
    sd = os.path.join(HERE, "topo", a.pas, a.part)
    out = os.path.join(ROOT, "runs", "duet_scout_topo", a.part, a.pas + ("_smoke" if a.smoke else "") + (("_" + a.tag) if a.tag else ""))
    os.makedirs(out, exist_ok=True)
    for f in ("log.txt", "summary.json", "result.json", "estimate.json"):     # a rerun of the same folder starts clean (Tee appends)
        if os.path.exists(os.path.join(out, f)):
            os.replace(os.path.join(out, f), os.path.join(out, f + ".prev"))
    import glob as _g                       # and never resumes an older run's checkpoint: the engine ties a checkpoint to part.py's sha,
    for f in _g.glob(os.path.join(out, "*ck*.npz")):   # which this setup (STLs, no part.py) does not have; a head smoke at h 1.8
        os.remove(f)                                    # resumed the h 1.6 smoke's ck.npz (3 Dec: 13275 values into 10301 cells)
    log = Tee(os.path.join(out, "log.txt"))
    setup, js = make_setup(sd, log=log)
    h = a.h or H_DEFAULT.get(a.part, NODE_H)
    gen = a.gen
    if not gen:                       # DEFAULT: the drawn part's volume less the interfaces as the grid holds them, at least 10 % of the room
        #   for a node or pod (their collars and pads are most of the drawn node, so it needs some volume to join them) and 3 % for the
        #   core, head and cradle (at 10 % the head's 7.9 cm3 and the cradle's 4.2 would double them)
        p0 = setup(h)
        solid_mm3 = float(p0.solid.sum()) * h ** 3; room_mm3 = float(p0.design.sum()) * h ** 3
        frac = 0.03 if a.part in ("core", "head", "cradle") else 0.1   # DEFAULT: the big parts' rooms are 10-15x their drawn volume
        gen = round(max(js["orig_mm3"] - solid_mm3, frac * room_mm3) / 1000.0, 2)
        log(f"gen: drawn part {js['orig_mm3']:.0f} mm3, interfaces {solid_mm3:.0f}, room {room_mm3:.0f} -> {gen} cm3")
        del p0
    # DEFAULT audit "warn" (3 Dec): the Duet's drawn bodies are interfaces only (collars, seats, pads, contact skins), yet on these small
    # nodes they are over the audit's 30 % drawn share (M7 61 %: the collars are most of a node); every audit finding stays in result.json
    base = dict(audit="warn", backend=BACKEND.get(a.part, "direct"))
    if not a.smoke:
        base.update(PASS_CAPS); base.update(PART_CAPS.get(a.part, {}))
    sets = dict(base, **parse_sets(a.set))
    if a.smoke:
        # 09:55: 2 iterations a stage (was 3): a node's smoke read 15 min (B3 947 s, B1 ~16 min) of which the held stages are most,
        # and every smoke delays a full run on a shared box; 2 still gives the light and the held rate (each stage's first is a warm-up)
        sets = dict(sets, **dict(min_stage=2, max_stage=2, hold_stage=2, early_beta=0))
    ds_path = os.path.join(sd, "drawn_strength.json")
    s = Settings(time_limit_s=a.time_limit, **sets)
    try:
        import pypardiso  # noqa: F401
        factor = "pardiso"
    except ImportError:
        factor = "splu (scipy; pypardiso not installed)"
    shash = setup_hash(sd)
    extra = dict(fmm_path=B.FMM_PATH, factor=factor, setup_hash=shash, pass_=a.pas, print_build_axis="+z (print frame)",
                 print_down_drone=js["print_down_drone"], R_drone_to_print=js["R_drone_to_print"], engine="noxen d9773ad topo v2 (duet/topo copy)")
    log(f"duet scout topo: {a.part} pass {a.pas} h {h} gen {gen} cm3 fmm {B.FMM_PATH} factor {factor} setup {shash}")
    drawn = None
    if os.path.exists(ds_path):
        drawn = json.load(open(ds_path))
        if drawn.get("h") != h or drawn.get("setup_hash") != shash:
            drawn = None
    if drawn is None:
        t0 = time.time()
        try:
            drawn = drawn_strength(setup, h, gen, s, os.path.join(sd, "orig.stl"), log)
        except Exception as e:                                    # noqa: BLE001
            drawn = dict(worst=None, fail=f"{type(e).__name__}: {str(e)[:300]}")
        drawn.update(h=h, setup_hash=shash, s=round(time.time() - t0, 1))
        json.dump(drawn, open(ds_path, "w"), indent=1, default=str)
    log(f"drawn part on the same grid and cases: worst {drawn.get('worst')} in {drawn.get('worst_case')} ({drawn.get('fail') or 'ok'})")
    max_worst = max(0.5, float(drawn["worst"] or 0.0)) if drawn.get("worst") else 1.0
    t0 = time.time()
    try:
        res = optimise(setup, h, gen, out, js["key"], settings=s, coarse=True, git=False, log=log, extra=extra, max_worst=max_worst)
    except Exception as e:                                        # noqa: BLE001  (an audit refusal, a reachability error)
        import traceback
        res = dict(name=js["key"], status="refused", fail=f"{type(e).__name__}: {str(e)[:2000]}", solid_ok=False, mass_g=None,
                   strength=dict(worst=None), **extra)
        log("REFUSED: " + res["fail"]); log(traceback.format_exc()[-3000:])
        json.dump(res, open(os.path.join(out, "result.json"), "w"), indent=1, default=str)
    stl = os.path.join(out, f"{js['key']}.stl")
    summ = dict(part=a.part, name=js["name"], pas=a.pas, smoke=a.smoke, h=h, backend=s.backend, caps=dict(min_stage=s.min_stage,
                max_stage=s.max_stage, hold_stage=s.hold_stage), time_limit_s=a.time_limit, gen_cm3=gen, setup_hash=shash, fmm_path=B.FMM_PATH,
                factor=factor, print_down_drone=js["print_down_drone"], status=res.get("status"), fail=res.get("fail"),
                engine_solid_ok=res.get("solid_ok"), mass_topo_g=res.get("mass_g"),
                mass_drawn_g=round(js["orig_mm3"] * RHO.get(a.part, 1.21) * 1e-3, 2), mass_engine_g=res.get("mass_g"), worst_topo=(res.get("strength") or {}).get("worst"),
                worst_topo_case=(res.get("strength") or {}).get("worst_case"), worst_drawn=drawn.get("worst"),
                worst_drawn_case=drawn.get("worst_case"), total_s=round(time.time() - t0), peak_gb=res.get("peak_gb"),
                iterations=len((res.get("layout") or {}).get("hist") or []) if isinstance(res.get("layout"), dict) else None)
    if os.path.exists(stl):
        summ["gate"] = gate(stl)
        t = trimesh.load(stl, force="mesh")
        pp = t.copy(); pp.apply_translation([0, 0, -pp.bounds[0][2]]); pp.export(os.path.join(out, f"{a.part}_print.stl"))
        R = np.asarray(js["R_drone_to_print"], float); T = np.eye(4); T[:3, :3] = R.T
        dd = t.copy(); dd.apply_transform(T); dd.export(os.path.join(out, f"{a.part}_drone.stl"))
        summ["print_extent_mm"] = np.round(pp.extents, 1).tolist()
        summ["mass_topo_g"] = round(float(t.volume) * RHO.get(a.part, 1.21) * 1e-3, 2)   # the row's own material, as the drawn mass
        wt, wd = summ["worst_topo"], summ["worst_drawn"]
        summ["accepted"] = bool(summ["gate"]["gate"]["ok"] and summ["gate"]["wall2"]["ok"] and wt is not None and
                                ((wd is not None and wt <= wd + 1e-9) or (wd is None and wt < 1.0)) and max(summ["print_extent_mm"]) <= 180)
    else:
        summ["accepted"] = False
    json.dump(summ, open(os.path.join(out, "summary.json"), "w"), indent=1, default=str)
    log("SUMMARY " + json.dumps(summ, default=str))


if __name__ == "__main__":
    main()
