"""Overseer Duet weight ladder: build every step of design.STEPS (cumulative over the kept ones), measure it, write
duet/overseer/weight_ladder.json.

Per step: build (design.main into its own folder), T7 downwash on that build (duet/tests/downwash.py, rods from its frame),
then T1 to T5 (duet/tests/run_struct.py) with --wash on that downwash, so every hover number counts the step's own blockage.
Run from the repo root:  python3 -m duet.overseer.ladder [outroot] [--only i,j]
"""
import os
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")
import sys, json, copy, argparse

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "duet", "tests"))
from duet.overseer import design as DS   # noqa: E402
import downwash as DW                    # noqa: E402
import run_struct as RS                  # noqa: E402


def measure(p, outdir, log=print):
    os.makedirs(outdir, exist_ok=True)
    D, p = DS.main(p, outdir=outdir, quiet=True)
    asm = os.path.join(outdir, f"{D.name}.assembly.json"); frm = os.path.join(outdir, f"{D.name}.frame.json")
    dw = DW.run(asm, frame=frm, log=None)
    wp = os.path.join(outdir, "downwash.json"); json.dump(dict(t7=dw), open(wp, "w"), indent=1, default=float)
    r = RS.run(frm, asm, log=lambda *a: None, chart=False, wash=wp)
    json.dump(r, open(os.path.join(outdir, "struct.json"), "w"), indent=1, default=float)
    hd = r["head"] if "head" in r else r["headline"]
    man = json.load(open(asm)); pr = man["parts"]
    nodes_g = sum(q["mass_g"] for q in pr if q.get("group") == "cage nodes")
    domes_g = sum(q["mass_g"] for q in pr if q.get("group") == "crushers")
    rods_g = sum(q["mass_g"] for q in pr if q.get("material") == "carbon" and ": cage (" in q["name"])
    cage = dict(total=round(nodes_g + domes_g + rods_g, 1), nodes=round(nodes_g, 1), seats=man.get("seat_mass_g", 0.0),
                members=round(rods_g, 1), domes=round(domes_g, 1))
    t3 = r["T3"]
    flight = [c for c in t3["cases"] if c["g"] <= 6.0]
    crash = [c for c in t3["cases"] if c["g"] > 6.0]
    out = dict(mass=round(hd["T1 mass_g"]["value"], 1), hover=hd["T2 hover_time_min"]["value"], wash=round(dw["loss_pct"]["value"], 2),
               tw=hd["T2 thrust_to_weight"]["value"], crash_min=hd["T4 v_survive_min_mps"]["value"], crash_mean=hd["T4 v_survive_mean_mps"]["value"],
               crash_corner=hd.get("T4 corner_v_survive_min_mps", {}).get("value"),
               first_mode=hd["T5 first_elastic_hz"]["value"],
               l2_mode=next((s.get("first_mode_hz") for s in r["T5"].get("sensors", []) if s["name"].startswith("L2")), None),
               t3_flight_worst=round(max(c["util_max"] for c in flight), 3) if flight else None,
               t3_crash_worst=round(max(c["util_max"] for c in crash), 3) if crash else None,
               cg_mm=hd["T1 cg_offset_mm"]["value"], cage_mass=cage["total"], cage_split=cage, self_checks=D.extra.get("self_checks"))
    log(f"  {out['mass']:.1f} g  hover {out['hover']} min  wash {out['wash']} %  T/W {out['tw']}  T4 {out['crash_min']} / {out['crash_mean']} "
        f"(corner {out['crash_corner']})  modes {out['first_mode']} / L2 {out['l2_mode']} Hz  T3 flight {out['t3_flight_worst']} crash {out['t3_crash_worst']}")
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(); ap.add_argument("outroot", nargs="?", default=os.path.join(HERE, "_ladder"))
    ap.add_argument("--only", help="comma list of step indexes to measure (the others are only applied)")
    ap.add_argument("--out", default=os.path.join(HERE, "weight_ladder.json"))
    a = ap.parse_args(argv)
    only = None if not a.only else {int(x) for x in a.only.split(",")}
    p = copy.deepcopy(DS.P_R4B); rows = []; prev = None
    old = json.load(open(a.out)) if os.path.exists(a.out) else []
    for i, st in enumerate(DS.STEPS):
        q = DS.apply_step(p, st)
        if only is None or i in only:
            print(f"[{i}] {st['step']}")
            m = measure(q, os.path.join(a.outroot, f"step{i:02d}"))
        else:
            m = next((r for r in old if r.get("step") == st["step"]), None)
            if m is None:
                print(f"[{i}] {st['step']} (no stored row: measuring)")
                m = measure(q, os.path.join(a.outroot, f"step{i:02d}"))
            m = dict(m)
        row = dict(step=st["step"], mass=m["mass"], dg=None if prev is None else round(m["mass"] - prev, 1), cage_mass=m.get("cage_mass"),
                   cage_split=m.get("cage_split"), hover=m["hover"], wash=m["wash"],
                   crash_min=m["crash_min"], crash_mean=m["crash_mean"], crash_corner=m.get("crash_corner"), tw=m.get("tw"),
                   first_mode=m.get("first_mode"), l2_mode=m.get("l2_mode"), t3_flight_worst=m.get("t3_flight_worst"),
                   t3_crash_worst=m.get("t3_crash_worst"), kept=st["kept"])
        rows.append(row)
        if st["kept"] == "yes":
            p = q; prev = m["mass"]
        elif prev is None:
            prev = m["mass"]
    json.dump(rows, open(a.out, "w"), indent=1)
    print(f"wrote {a.out}")


if __name__ == "__main__":
    main()
