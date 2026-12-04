"""The landing model field (REDO item 1, duet/LANDING_MODEL.md): every model variant on both drones' V2 frames.

python3 duet/tests/landing_field.py <scout|overseer> <stage> [out.json]
  stage qs    quasi-static: the capacity sets on today's path, qs_meff, the tilt sets, the bumper rate paths
        dyn   the dynamic solve: a ladder of drop heights on the governing cases (every capacity set read off each run),
              then the dynamic variants (damping, friction, crush energy return, soft ground, no Euler plateau) on the
              dynamic worst case
        bump  the bumper test: v2land's B and B_alt per drone under the key variants (does the pick flip)
Writes (merges) duet/results/landing_model_field_<drone>.json. Every height is F (frame model) unless marked.
"""
import os
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")
import sys, json, math, time, copy
import numpy as np
import warnings
warnings.filterwarnings("ignore")

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, HERE); sys.path.insert(0, ROOT)
import frame as F                      # noqa: E402
import landing_model as LM             # noqa: E402

FRAMES = {"scout": ("duet/scout/scout_duet.frame.json", "duet/scout/scout_duet.assembly.json"),
          "overseer": ("duet/overseer/overseer_duet_topo.frame.json", "duet/overseer/overseer_duet_topo.assembly.json")}

# the capacity sets (research ranges in duet/LANDING_MODEL.md)
CAPSETS = {
    "today": {},
    "glue 4": dict(tau=4.0), "glue 6": dict(tau=6.0), "glue 8": dict(tau=8.0),
    "bearing 20": dict(bearing=20.0), "bearing 30": dict(bearing=30.0), "bearing 50": dict(bearing=50.0),
    "layer r 0.45": dict(r_pctg=0.45, r_cf=0.50), "layer r 0.75": dict(r_pctg=0.75, r_cf=0.80),
    "layer r 1.0": dict(r_pctg=1.0, r_cf=1.0),
    "layer rule max": dict(layer_rule="max"), "layers off": dict(layer_rule="off"),
    "rods bend": dict(rods="bend"), "rods buckled": dict(rods="buckled"), "rods euler": dict(rods="euler"),
    "rods crush": dict(rods="crush"), "rods crush c0.318": dict(rods="crush", crush_c=0.318),
    "strength rate 1.2": dict(rate=1.2), "strength rate 1.4": dict(rate=1.4),
    "knock 0.7": dict(knock=0.7), "bond 3d": dict(bond_cap_d=3.0),
    # the pick and its brackets (LANDING_MODEL.md): v2 = J-B Weld in a printed socket (6 MPa) at impact rate 1.2 on every
    # printed and glue capacity, rods surviving (Spark's crashes); v2 rods = the same with buckled rods failing (the margin)
    "v2": dict(LM.CAP_V2),
    "v2 rods": dict(LM.CAP_V2, rods="buckled"),
    "v2 low": dict(LM.CAP_V2, tau=4.0, rate=1.0, bearing=30.0),
    "v2 high": dict(LM.CAP_V2, tau=8.0, rate=1.4),
}
LADDER = {"scout": [12, 20, 32, 50, 80, 130], "overseer": [8, 14, 24, 40, 65, 105]}
DYN_VARIANTS = {
    "base, solved as the variants are": {},                 # the ladder's height and the secant's differ by a few %
    "zeta 0.02": dict(zeta=0.02), "zeta 0.10": dict(zeta=0.10),
    "friction free": dict(friction="free"), "friction stick": dict(friction="stick"),
    "crush returns 70 %": dict(eta=0.3), "crush returns 30 %": dict(eta=0.7),
    "soft ground (grass)": dict(k_n=300.0), "no Euler plateau": dict(plateau=False),
}


def load(drone, path=None):
    fr, am = FRAMES[drone]
    return F.Model(json.load(open(os.path.join(ROOT, path or fr))), layers=True, assembly=os.path.join(ROOT, am))


def out_path(drone):
    return os.path.join(ROOT, "duet", "results", f"landing_model_field_{drone}.json")


def save(drone, key, val, path=None):
    p = path or out_path(drone)
    J = json.load(open(p)) if os.path.exists(p) else {}
    J[key] = val
    json.dump(J, open(p, "w"), indent=1, default=float)


def node_kind(M, name):
    try:
        return M.node_kinds[M.node_names.index(name)]
    except Exception:
        return ""


def member_info(M, where):
    for mm in M.members:
        if mm["name"] == where:
            return dict(material=str(mm["material"]), section=str(mm.get("section", "")))
    return dict(material="spring" if where else "", section="")


def evaluate(M, paths, capsets, h_scale=None):
    """per capacity set: worst height, its case, check, member, and the five lowest cases (each path's loads computed once)"""
    names = list(capsets)
    capl = [LM.Caps(M, LM.capset(**capsets[k])) for k in names]
    rows = {k: [] for k in names}
    for p in paths:
        rs = LM.qs_first_failure_multi(M, p, capl)
        s = (h_scale or {}).get(p["name"], 1.0)
        for k, r in zip(names, rs):
            rows[k].append(dict(case=p["name"], kind=p["case"].get("kind_l", ""), h=round(r["h_cm"] * s, 1), check=r["check"],
                                where=r["where"][:60], open=bool(r.get("open", False))))
    out = {}
    for nm in names:
        rr = sorted(rows[nm], key=lambda x: x["h"])
        w = rr[0]
        out[nm] = dict(worst=w["h"], case=w["case"], check=w["check"], where=w["where"],
                       low5=[(x["h"], x["case"], x["check"], x["where"]) for x in rr[:5]],
                       by_kind={k: min(x["h"] for x in rr if x["kind"] == k) for k in sorted({x["kind"] for x in rr})})
        print(f"  {nm:22s} {w['h']:7.1f}  {w['case'][:42]:42s} {w['check']:12s} {w['where'][:24]}", flush=True)
    return out


def paths_for(M, cases):
    out = []
    for c in cases:
        t = time.time(); p = LM.qs_path(M, c); p["case"] = c; out.append(p)
    return out


def stage_qs(drone):
    M = load(drone); t0 = time.time()
    print(drone, "mass", round(M.total_mass, 1), "g; members", len(M.members), flush=True)
    cases = LM.case_set(M)
    P0 = paths_for(M, cases)
    print("paths", len(P0), round(time.time() - t0, 1), "s", flush=True)
    save(drone, "qs_capsets", evaluate(M, P0, CAPSETS))
    # qs_meff: one-node cases get only the effective mass at the point
    m = M.total_mass; scale = {}
    for p in P0:
        pt = LM.one_node_point(M, p["case"])
        if pt is not None:
            scale[p["name"]] = m / LM.m_eff(M, pt[0], pt[1])
    print("qs_meff m/m_eff range", round(min(scale.values()), 2), round(max(scale.values()), 2), flush=True)
    save(drone, "qs_meff", dict(evaluate(M, P0, {k: CAPSETS[k] for k in ("today", "glue 4", "rods buckled", "v2")}, scale),
                                ratio={k: round(v, 3) for k, v in scale.items()}))
    # tilt sets (faces and feet at the same tilt; flat and the corners as today)
    base_fc = [p for p in P0 if p["case"].get("kind_l") in ("flat", "corner")]
    TS = {}
    for t in (10, 30, 45):
        cs = LM.case_set(M, tilt=t, foot_tilt=t, corners=False, flat=False)
        TS[f"tilt {t} (faces and feet)"] = evaluate(M, base_fc + paths_for(M, cs),
                                                    {k: CAPSETS[k] for k in ("today", "glue 4", "v2")})
        save(drone, "qs_tilts", TS)
    # bumper rate paths (the bumper laws' forces x rate / 1.5)
    RS = {}
    for r in (1.0, 1.25, 1.75, 2.0):
        Mr = LM.scale_bumpers(load(drone), r / 1.5)
        RS[f"bumper rate {r}"] = evaluate(Mr, paths_for(Mr, LM.case_set(Mr)), {k: CAPSETS[k] for k in ("today", "glue 4", "v2")})
        save(drone, "qs_bumper_rate", RS)
    save(drone, "qs_time_s", round(time.time() - t0, 1))


def stage_qsrest(drone):
    """the tilt sets and the bumper rates again on today, glue 4, v2 and v2 rods (after a change to the v2 capacities); its own
    file (landing_model_field_<drone>_qsrest.json), so it can run beside the dyn stage; the report reads it over the main one"""
    M = load(drone)
    qp = out_path(drone).replace(".json", "_qsrest.json")
    keys = ("today", "glue 4", "v2", "v2 rods")
    base_fc = [p for p in paths_for(M, LM.case_set(M, tilt=0, foot_tilt=0)) if p["case"].get("kind_l") in ("flat", "corner")]
    TS = {}
    for t in (10, 30, 45):
        cs = LM.case_set(M, tilt=t, foot_tilt=t, corners=False, flat=False)
        TS[f"tilt {t} (faces and feet)"] = evaluate(M, base_fc + paths_for(M, cs), {k: CAPSETS[k] for k in keys})
        save(drone, "qs_tilts", TS, path=qp)
    RS = {}
    for r in (1.0, 1.25, 1.75, 2.0):
        Mr = LM.scale_bumpers(load(drone), r / 1.5)
        RS[f"bumper rate {r}"] = evaluate(Mr, paths_for(Mr, LM.case_set(Mr)), {k: CAPSETS[k] for k in keys})
        save(drone, "qs_bumper_rate", RS, path=qp)


def stage_qscap(drone):
    """only the capacity sets and qs_meff on today's path (after a change to CAPSETS: a minute a drone)"""
    M = load(drone)
    P0 = paths_for(M, LM.case_set(M))
    save(drone, "qs_capsets", evaluate(M, P0, CAPSETS))
    m = M.total_mass; scale = {}
    for p in P0:
        pt = LM.one_node_point(M, p["case"])
        if pt is not None:
            scale[p["name"]] = m / LM.m_eff(M, pt[0], pt[1])
    save(drone, "qs_meff", dict(evaluate(M, P0, {k: CAPSETS[k] for k in ("today", "glue 4", "rods buckled", "v2")}, scale),
                                ratio={k: round(v, 3) for k, v in scale.items()}))


def governing(M, J):
    """the dynamic cases: flat, the two worst tilts, the two worst one-foot cases, the worst corner (from today's QS)"""
    cases = LM.case_set(M)
    caps = LM.Caps(M, LM.capset())
    rows = []
    for c in cases:
        r = LM.qs_first_failure(M, LM.qs_path(M, c), caps)
        rows.append((r["h_cm"], c))
    rows.sort(key=lambda x: x[0])
    pick = []
    for kind, n in (("flat", 1), ("tilt20", 2), ("one foot 30", 2), ("corner", 1)):
        k = [x for x in rows if x[1].get("kind_l") == kind][:n]
        pick += k
    return pick


def stage_dyn(drone, ladder=None):
    M = load(drone); t0 = time.time()
    pick = governing(M, None)
    capsl = [LM.Caps(M, LM.capset(**kw)) for kw in CAPSETS.values()]
    names = list(CAPSETS)
    res = {}
    for hq, c in pick:
        D = LM.Dyn(M, dt=0.05)
        ups = []; stats = []
        for h in (ladder or LADDER[drone]):
            t = time.time()
            pk, st = LM.dyn_case(M, c, h, capsl, dyn=D)
            ups.append(pk); st["wall_s"] = round(time.time() - t, 1); stats.append(st)
            print(f"  {c['name'][:44]:44s} h {h:4d}  today util {pk[0][0]:.2f} {pk[0][1]} {pk[0][2][:20]}  "
                  f"{st['wall_s']} s unconv {st['unconverged']}", flush=True)
            if min(p[0] for p in pk) > 1.3:
                break
        hs = (ladder or LADDER[drone])[:len(ups)]
        per = {}
        for q, nm in enumerate(names):
            us = [u[q][0] for u in ups]
            h, flag = LM.ladder_height(hs, us)
            k = next((i for i, u in enumerate(us) if u >= 1.0), len(us) - 1)
            per[nm] = dict(h=round(h, 1), flag=flag, check=ups[k][q][1], where=ups[k][q][2][:60])
        res[c["name"]] = dict(kind=c.get("kind_l"), qs_today=round(hq, 1), ladder=hs,
                              util_today=[round(u[0][0], 3) for u in ups], per_capset=per, stats=stats)
        save(drone, "dyn_cases", res)
    # per capset worst over the dynamic cases
    worst = {}
    for nm in names:
        best = min(((v["per_capset"][nm]["h"], k, v["per_capset"][nm]) for k, v in res.items()), key=lambda x: x[0])
        worst[nm] = dict(worst=best[0], case=best[1], check=best[2]["check"], where=best[2]["where"], flag=best[2]["flag"])
        print(f"  dyn {nm:22s} {best[0]:7.1f} {best[1][:40]} {best[2]['check']} {best[2]['where'][:24]}", flush=True)
    save(drone, "dyn_capsets", worst)
    save(drone, "dyn_time_s", round(time.time() - t0, 1))
    dyn_variants(drone, M, worst, pick)


def dyn_variants(drone, M, worst, pick=None, path=None, names=None, key="dyn_variants"):
    """the dynamic variants (damping, friction, the bumpers' give-back, ground, plateau) on the pick's (v2) dynamic worst case,
    each to the height where its peak utilisation reaches 1"""
    wcase = worst["v2"]["case"]
    cases = [cc for _, cc in pick] if pick else LM.case_set(M)
    c = next(cc for cc in cases if cc["name"] == wcase)
    h0 = worst["v2"]["worst"]
    caps = LM.Caps(M, LM.capset(**CAPSETS["v2"]))
    var = {"base (zeta 0.05, mu 0.6, crush returns 50 %, concrete)": dict(h=h0)}
    for nm, kw in DYN_VARIANTS.items():
        if names and nm not in names:
            continue
        t = time.time()
        h, runs = LM.dyn_adaptive(M, c, caps, h0, dt=0.05, **kw)
        var[nm] = dict(h=round(h, 1), runs=[(round(a, 1), round(b, 3), cc_, w[:40]) for a, b, cc_, w in runs],
                       wall_s=round(time.time() - t, 1))
        print(f"  variant {nm:24s} {h:7.1f}  {runs[-1][2]} {runs[-1][3][:24]}", flush=True)
        save(drone, key, dict(case=wcase, caps="v2", variants=var), path=path)


def stage_dynland(drone):
    """damping and friction on the worst LANDING case under the pick (flat, tilt or one foot; the Overseer's worst case is a
    35 g side hit on a corner, which the damping moved 8 x)"""
    M = load(drone)
    J = json.load(open(out_path(drone)))
    land = {c: v["per_capset"]["v2"] for c, v in J["dyn_cases"].items() if not c.startswith("corner")}
    wc = min(land, key=lambda c: land[c]["h"])
    worst = {"v2": dict(case=wc, worst=land[wc]["h"])}
    print(f"  landing worst {land[wc]['h']} {wc}", flush=True)
    dyn_variants(drone, M, worst, None, path=out_path(drone).replace(".json", "_dynland.json"),
                 names=("zeta 0.02", "zeta 0.10", "friction free", "friction stick"), key="dyn_variants_landing")


def stage_dynvar(drone):
    """the dynamic variants alone, from the saved dyn_capsets (own file, so it can run beside the bump stage)"""
    M = load(drone)
    J = json.load(open(out_path(drone)))
    dyn_variants(drone, M, J["dyn_capsets"], None, path=out_path(drone).replace(".json", "_dynvar.json"))


def bump_setup(drone):
    """v2land's model pieces for the bumper pick (choice.json T, B, B_alt; sockets 1.5 x deep as in the bumper study)"""
    from duet.bumpers import drones as DR, v2land as VL, v2 as V2
    keys_spec = ("kind", "H", "rho", "R", "a", "A", "C", "r_in", "law", "wall_rho", "wall", "name", "cap", "rho_cap")  # v2build
    ch0 = json.load(open(os.path.join(ROOT, "duet", "bumpers", "print_v2", "choice.json")))[drone]
    ch = {k: V2.spec(drone, **{a: v for a, v in ch0[k].items() if a in keys_spec}) for k in ("T", "B", "B_alt")}
    D = DR.load(drone)
    zf0 = VL.zf_table

    def zf_fill(name):
        """interface.json lists 4 of the Overseer's 8 tops (4 Dec): a top it does not list takes the listed tops' mean face
        height (E); the bottoms are all listed"""
        z = dict(zf0(name))
        for side in "TB":
            vs = [v for k, v in z.items() if k.startswith(side)]
            for n in D["nodes"]:
                if n.startswith(side) and n not in z and vs:
                    z[n] = sum(vs) / len(vs)
        return z
    VL.zf_table = zf_fill
    return VL, D, ch


def stage_bumpv2(drone):
    """B and B_alt under the picked model itself (LM.run_v2: QS pass, every case screened dynamically, the 3 worst solved)"""
    VL, D, ch = bump_setup(drone)
    qp = os.path.join(ROOT, "duet", "results", f"landing_model_field_{drone}_bumpv2.json")
    t0 = time.time()
    for b in ("B", "B_alt"):
        M = VL.model(D, ch["T"], ch[b])
        print(f"  bumper {b}: {M.total_mass:.1f} g", flush=True)
        r = LM.run_v2(M, dyn=True, log=lambda s: print(s, flush=True))
        save(drone, b, r, path=qp)
        print(f"  bumpv2 {b} worst {r['summary']['worst_cm']} {r['summary']['worst_case'][:40]} {r['summary']['worst_fail'][:40]}",
              flush=True)
    save(drone, "time_s", round(time.time() - t0, 1), path=qp)


def stage_confirm(drone):
    """LM.confirm_pass on the saved results: the field frame at its dynamic v2 worst (the ladder solved six QS-chosen cases), and
    B and B_alt at their bumpv2 worst (their screens ran at 0.3 x the QS worst, which for B_alt was 13.8 cm on the Scout)"""
    qp = os.path.join(ROOT, "duet", "results", f"landing_model_field_{drone}_confirm.json")
    caps_kw = dict(LM.CAP_V2)
    t0 = time.time()
    J = json.load(open(out_path(drone)))
    M = load(drone)
    caps = LM.Caps(M, LM.capset(**caps_kw))
    hw = J["dyn_capsets"]["v2"]["worst"]
    us, added = LM.confirm_pass(M, caps, LM.case_set(M), hw, set(J["dyn_cases"]), log=lambda s: print(s, flush=True))
    save(drone, "field", dict(hw=hw, u=us, added=added), path=qp)
    bp = os.path.join(ROOT, "duet", "results", f"landing_model_field_{drone}_bumpv2.json")
    if os.path.exists(bp):
        BV = json.load(open(bp))
        VL, D, ch = bump_setup(drone)
        for b in ("B", "B_alt"):
            if b not in BV:
                continue
            Mb = VL.model(D, ch["T"], ch[b])
            cb = LM.Caps(Mb, LM.capset(**caps_kw))
            hwb = BV[b]["summary"]["worst_cm"]
            print(f"  bumper {b} at {hwb} cm", flush=True)
            us, added = LM.confirm_pass(Mb, cb, LM.case_set(Mb), hwb, {c["case"] for c in BV[b]["cases"]},
                                        log=lambda s: print(s, flush=True))
            hn = min([hwb] + [a["h_cm"] for a in added])
            save(drone, b, dict(hw=hwb, u=us, added=added, worst_cm=hn), path=qp)
            print(f"  confirm {b}: {hwb} -> {hn}", flush=True)
    save(drone, "time_s", round(time.time() - t0, 1), path=qp)


def stage_bump(drone):
    """v2land's B and B_alt (the bumper pick) under the key model variants"""
    VL, D, ch = bump_setup(drone)
    t0 = time.time()
    keys = ("today", "glue 4", "rods buckled", "rods crush", "v2", "v2 rods", "v2 low")
    out = {}
    for b in ("B", "B_alt"):
        r = {}
        M = VL.model(D, ch["T"], ch[b])
        P = paths_for(M, LM.case_set(M))
        r["qs"] = evaluate(M, P, {k: CAPSETS[k] for k in keys})
        save(drone, "bump", dict(out, **{b: r}))
        for rate in (1.0, 2.0):
            Mr = LM.scale_bumpers(VL.model(D, ch["T"], ch[b]), rate / 1.5)
            r[f"qs bumper rate {rate}"] = evaluate(Mr, paths_for(Mr, LM.case_set(Mr)), {k: CAPSETS[k] for k in ("today", "v2")})
            save(drone, "bump", dict(out, **{b: r}))
        # dynamic: the QS worst case and the worst one-foot case, today's and v2 capacities (BUMP_NODYN=1 skips it: the
        # bumpv2 stage runs the pick itself on both bumpers, so this is only a cross-check; the Overseer's was skipped, 4 Dec)
        rows = sorted(P, key=lambda p: LM.qs_first_failure(M, p, LM.Caps(M, LM.capset()))["h_cm"])
        dyn = {}
        for p in ([] if os.environ.get("BUMP_NODYN") else rows[:2]):
            for nm in ("today", "v2"):
                h0 = r["qs"][nm]["worst"]
                h, runs = LM.dyn_adaptive(M, p["case"], LM.Caps(M, LM.capset(**CAPSETS[nm])), h0, dt=0.05)
                dyn[f"{p['name'][:40]} | {nm}"] = dict(h=round(h, 1), last=runs[-1][2:])
                print(f"  {b} dyn {p['name'][:40]} {nm}: {h:.1f}", flush=True)
                r["dyn"] = dyn
                save(drone, "bump", dict(out, **{b: r}))
        out[b] = r
    save(drone, "bump", out)
    save(drone, "bump_time_s", round(time.time() - t0, 1))


if __name__ == "__main__":
    drone, stage = sys.argv[1], sys.argv[2]
    {"qs": stage_qs, "qscap": stage_qscap, "qsrest": stage_qsrest, "dyn": stage_dyn, "dynvar": stage_dynvar, "bump": stage_bump,
     "bumpv2": stage_bumpv2, "confirm": stage_confirm, "dynland": stage_dynland}[stage](drone)
