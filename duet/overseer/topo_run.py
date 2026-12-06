"""Run Spark's v2 topology engine (duet/topo) on one Duet Overseer part from its setup (duet/overseer/topo/<pass>/<part>/, written
by topo_prep.py), then gate and record it. The Scout's runner (duet/scout/topo_run.py) with the Overseer's paths: its helpers are
imported (read only).

  python3 duet/overseer/topo_run.py <part> --pass pass1 --smoke            # 2 iterations a stage: s / iteration, peak memory
  python3 duet/overseer/topo_run.py <part> --pass pass1 --time-limit 7200  # the full run -> duet/overseer/topo_runs/<part>/<pass>/

After the engine: nox/solid_check.py on the exact file (the gate, erode 0.9) and at erode 1.0 (no wall under 2.0 mm); the drawn part's
own strength on the same grid and cases (topo.build.strength on orig.stl); the print-pose STL (<part>_print.stl, build axis +z, on
the bed) and the drone-pose STL (<part>_drone.stl, R^T). Accepted (summary.json "accepted"): gate PASS on the exact file, no wall
under 2.0, worst index no worse than the drawn part's (or under 1 where the drawn part reads none), print extent <= 180.
"""
import os, re, sys, json, time, argparse, glob, resource
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
DUET = os.path.dirname(HERE)
ROOT = os.path.dirname(DUET)
sys.path.insert(0, DUET)                 # `topo` = duet/topo (v2)
sys.path.insert(0, ROOT)
import trimesh                           # noqa: E402
from duet.scout.topo_run import make_setup, gate, drawn_strength, setup_hash   # noqa: E402  (read only)

# DEFAULT caps (4 Dec, the Scout's pass-1 caps): each beta stage stops at 15 iterations, each held stage at 20; the big parts 25
PASS_CAPS = dict(min_stage=6, max_stage=15, hold_stage=20)
PART_CAPS = dict(core=dict(min_stage=10, max_stage=25, hold_stage=25), head=dict(min_stage=8, max_stage=20, hold_stage=20),
                 carrier=dict(min_stage=8, max_stage=20, hold_stage=20))
PART_CAPS.update(coreA=PART_CAPS["core"], coreB=PART_CAPS["core"])     # the core's two pieces (topo_piece.py, round 2): the core's caps
BIG = ("core", "head", "carrier", "coreA", "coreB")
from duet.lib import materials as MATS   # noqa: E402


def _rho(js):
    return MATS.MAT["pctg_cf" if str(js.get("material", "")).upper() == "PCTG-CF" else "pctg"]["rho"]


RHO = MATS.MAT["pctg"]["rho"]            # g / cm3, PCTG (duet/lib/materials.py: 3D-Fuel Pro PCTG 1.23, was 1.21); a PCTG-CF setup its own


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("part")
    ap.add_argument("--pass", dest="pas", default="pass1")
    ap.add_argument("--smoke", action="store_true")
    ap.add_argument("--smoke-it", type=int, default=2, help="the smoke's iterations a stage (the node room's smokes, 5 Dec: 3)")
    ap.add_argument("--h", type=float)
    ap.add_argument("--gen", type=float, help="generated volume, cm3 (default the drawn part less its interfaces, >= a share of the room)")
    ap.add_argument("--time-limit", type=float, default=2 * 3600)
    ap.add_argument("--set", action="append", default=[])
    ap.add_argument("--tag", default="")
    ap.add_argument("--note", default="", help="a line for summary.json (a rerun says why)")
    ap.add_argument("--room-floor", type=float, help="the least generated volume as a share of the room (default 0.03 for the big "
                    "parts, 0.1 the rest); 0: the drawn part's free material alone (round 2: the nodes' rooms are 10 to 70 x their free "
                    "material, so the floor alone made them heavier than drawn)")
    ap.add_argument("--gen-scale", type=float, default=1.0, help="x the default generated volume: under 1 a lighter part than drawn, "
                    "kept only if its worst case is still no higher than the drawn part's (the 'light' runs, DEFAULT 0.7)")
    ap.add_argument("--max-worst", type=float, default=0.0, help="the index the part must meet outright (duet/lib/node_req.py, 5 Dec: "
                    "the requirement, its limits folded into the loads, so 1.0); accepted then on worst <= it, not on the drawn part's")
    ap.add_argument("--rebuild-from", help="a run folder whose density.npz (a finished layout of this setup) is built and checked again, "
                    "the layout not rerun (topo.run.rebuild): the core's layout finished and its build was killed by the box (4 Dec)")
    a = ap.parse_args()
    from topo import Settings, optimise
    from topo.run import parse_sets, Tee, rebuild
    from topo import build as B
    sd = os.path.join(HERE, "topo", a.pas, a.part)
    out = os.path.join(HERE, "topo_runs", a.part, a.pas + ("_smoke" if a.smoke else "") + (("_" + a.tag) if a.tag else ""))
    os.makedirs(out, exist_ok=True)
    for f in ("log.txt", "summary.json", "result.json"):
        if os.path.exists(os.path.join(out, f)):
            os.replace(os.path.join(out, f), os.path.join(out, f + ".prev"))
    for f in glob.glob(os.path.join(out, "*ck*.npz")):
        os.remove(f)
    log = Tee(os.path.join(out, "log.txt"))
    setup, js = make_setup(sd, log=log)
    pj = os.path.join(HERE, "topo", a.pas, "prep.json")
    req = bool(json.load(open(pj)).get("req")) if os.path.exists(pj) else False   # pass5: the requirement, a hard pass at 1.0
    h = a.h or js.get("h") or 1.0
    gen = a.gen
    if not gen:                       # DEFAULT (the Scout's): the drawn part less the interfaces as the grid holds them, at least 10 % of
        p0 = setup(h)                 # the room for a node or pod and 3 % for the big parts
        solid_mm3 = float(p0.solid.sum()) * h ** 3; room_mm3 = float(p0.design.sum()) * h ** 3
        frac = a.room_floor if a.room_floor is not None else (0.03 if a.part in BIG else 0.1)
        gen = round(a.gen_scale * max(js["orig_mm3"] - solid_mm3, frac * room_mm3) / 1000.0, 2)
        log(f"gen: drawn part {js['orig_mm3']:.0f} mm3, interfaces {solid_mm3:.0f}, room {room_mm3:.0f}, x {a.gen_scale} -> {gen} cm3")
        del p0
    base = dict(audit="warn", backend="direct")
    if not a.smoke:
        base.update(PASS_CAPS); base.update(PART_CAPS.get(a.part, {}))
    sets = dict(base, **parse_sets(a.set))
    if a.smoke:
        sets = dict(sets, **dict(min_stage=a.smoke_it, max_stage=a.smoke_it, hold_stage=a.smoke_it, early_beta=0))
    s = Settings(time_limit_s=a.time_limit, **sets)
    try:
        import pypardiso  # noqa: F401
        factor = "pardiso"
    except ImportError:
        factor = "splu (scipy; pypardiso not installed)"
    shash = setup_hash(sd)
    extra = dict(fmm_path=B.FMM_PATH, factor=factor, setup_hash=shash, pass_=a.pas, print_build_axis="+z (print frame)",
                 print_down_drone=js["print_down_drone"], R_drone_to_print=js["R_drone_to_print"], engine="duet/topo v2")
    log(f"duet overseer topo: {a.part} pass {a.pas} h {h} gen {gen} cm3 fmm {B.FMM_PATH} factor {factor} setup {shash}")
    ds_path = os.path.join(sd, "drawn_strength.json")
    drawn = json.load(open(ds_path)) if os.path.exists(ds_path) else None
    if drawn and (drawn.get("h") != h or drawn.get("setup_hash") != shash):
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
    if req:                                  # (Spark 5 Dec: every case's loads went in at x 1 / its limit, so 1.0 is the pass)
        max_worst = 1.0
    if a.max_worst > 0:                      # the same from the command line (the nodes' requirement setups, duet/lib/node_req.py)
        req = True; max_worst = a.max_worst
        log(f"max worst {max_worst} (the requirement, outright; the drawn part's {drawn.get('worst')} is not the bar)")
    t0 = time.time()
    try:
        if a.rebuild_from:
            res = rebuild(setup, h, gen, os.path.join(ROOT, a.rebuild_from) if not os.path.isabs(a.rebuild_from) else a.rebuild_from,
                          out, js["key"], settings=s, log=log, extra=dict(extra, rebuilt_from_run=a.rebuild_from))
        else:
            res = optimise(setup, h, gen, out, js["key"], settings=s, coarse=True, git=False, log=log, extra=extra, max_worst=max_worst)
    except Exception as e:                                        # noqa: BLE001
        import traceback
        res = dict(name=js["key"], status="refused", fail=f"{type(e).__name__}: {str(e)[:2000]}", solid_ok=False, mass_g=None,
                   strength=dict(worst=None), **extra)
        log("REFUSED: " + res["fail"]); log(traceback.format_exc()[-3000:])
        json.dump(res, open(os.path.join(out, "result.json"), "w"), indent=1, default=str)
    stl = os.path.join(out, f"{js['key']}.stl")
    peak = round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1e6, 2)
    summ = dict(part=a.part, name=js["name"], pas=a.pas, tag=a.tag, gen_scale=a.gen_scale, smoke=a.smoke, h=h, backend=s.backend, caps=dict(min_stage=s.min_stage,
                max_stage=s.max_stage, hold_stage=s.hold_stage), time_limit_s=a.time_limit, gen_cm3=gen, setup_hash=shash,
                fmm_path=B.FMM_PATH, factor=factor, print_down_drone=js["print_down_drone"], status=res.get("status"), fail=res.get("fail"),
                engine_solid_ok=res.get("solid_ok"), mass_drawn_g=round(js["orig_mm3"] * _rho(js) * 1e-3, 2), mass_engine_g=res.get("mass_g"),
                worst_topo=(res.get("strength") or {}).get("worst"), worst_topo_case=(res.get("strength") or {}).get("worst_case"),
                worst_drawn=drawn.get("worst"), worst_drawn_case=drawn.get("worst_case"), total_s=round(time.time() - t0),
                peak_gb=res.get("peak_gb") or peak, peak_rss_gb=peak,
                iterations=len((res.get("layout") or {}).get("hist") or []) if isinstance(res.get("layout"), dict) else None)
    # the time limit is wall clock: past 75 % of it the engine ends each stage after 3 iterations (hurry), at 100 % it stops; a run
    # that hurried or hit it is not accepted, and the queue reruns it (the controller, 4 Dec: RC pass3 ran at nice 19 on a loaded box)
    stops = re.findall(r"layout: stopped \((\w+)\) at it (\d+), beta (\d+), (\d+) s", open(os.path.join(out, "log.txt")).read())
    if stops:
        why, _, _, ts = stops[-1]
        summ.update(layout_stop=why, layout_s=int(ts),
                    hurried=bool(why == "time" or (a.time_limit and int(ts) > 0.75 * a.time_limit)))
    if a.note:
        summ["note"] = a.note
    if os.path.exists(stl):
        summ["gate"] = gate(stl)
        t = trimesh.load(stl, force="mesh")
        pp = t.copy(); pp.apply_translation([0, 0, -pp.bounds[0][2]]); pp.export(os.path.join(out, f"{a.part}_print.stl"))
        R = np.asarray(js["R_drone_to_print"], float); T = np.eye(4); T[:3, :3] = R.T
        dd = t.copy(); dd.apply_transform(T); dd.export(os.path.join(out, f"{a.part}_drone.stl"))
        summ["print_extent_mm"] = np.round(pp.extents, 1).tolist()
        summ["mass_topo_g"] = round(float(t.volume) * _rho(js) * 1e-3, 2)
        wt, wd = summ["worst_topo"], summ["worst_drawn"]
        strong = (wt is not None and wt <= max_worst + 1e-9) if req else (wt is not None and ((wd is not None and wt <= wd + 1e-9) or (wd is None and wt < 1.0)))
        summ["accepted"] = bool(not summ.get("hurried") and summ["gate"]["gate"]["ok"] and summ["gate"]["wall2"]["ok"] and strong
                                and max(summ["print_extent_mm"]) <= 180)
        summ["max_worst"] = max_worst
        summ["rule"] = ("requirement: worst <= 1.0 on the x 1 / limit loads (the fine-grid rate, topo_rate.py, is the final word)" if req
                        else "no weaker than drawn")
    else:
        summ["accepted"] = False
    json.dump(summ, open(os.path.join(out, "summary.json"), "w"), indent=1, default=str)
    log("SUMMARY " + json.dumps(summ, default=str))


if __name__ == "__main__":
    main()
