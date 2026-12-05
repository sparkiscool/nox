"""The TPU2 field's verdicts (duet/overseer/tpu2_field.py collect): each candidate's durability, rules and score, the pick and two
runners-up, into duet/results/overseer_v2_tpu_field.json. Sources for every durability number: duet/overseer/TPU_V2.md, section 3.

Score: the safe landing height (the lowest of the five governing landings, cm, F) per kg of drone (hit tolerance per gram: the
safe landing energy per mass is g h, so h / M ranks the same within 3 %); gates: durability, the side and front hits at 1.5 m/s,
sensor mounts >= 100 Hz with a soft mount (DEFAULT, hard rules), the soft mount's TPU (a Spark question, not a gate). Within 3 % of
the best score the lightest wins (DEFAULT).
"""
import glob, json, math, os, statistics

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
OUT = os.path.join(ROOT, "duet", "results", "tpu2")
FIELD = os.path.join(ROOT, "duet", "results", "overseer_v2_tpu_field.json")
TIE = 0.03

# durability (E from P; TPU_V2.md section 3): landings of the design energy a pad survives by how deep the design landing goes
LIFE = {"plateau": (1e4, "the cells fold and come back: printed TPU honeycombs take repeated compressions to densification with no "
                         "failure (Bates 2016), a TPU lattice stays intact over 1e4 to 1e5 cycles at 40 % strain (Hatamleh 2021)"),
        "densifying": (3e3, "the walls touch and the force climbs: repeated to densification without failure (Bates 2016), no "
                            "failure in 1000 cycles at up to 0.7 of the break stress (Rigotti 2021); E 1e3 to 1e4"),
        "bottomed": (5e2, "the pad is crushed onto the screw heads: the TPU is pinched over the heads, local strain past the "
                          "densified band, E under 1e3")}
SOFTENING = "10 to 40 % in the first 15 to 30 crushes, then stable (Gavazzoni 2021, Bustihan 2025): pre-crush each pad 30 times"
YEAR_LOSS = {"walled": 5.0, "open": 12.0, "iso": 8.0, "iso_preload": 50.0}     # % stiffness a year, E (TPU_V2.md 3)


def knee(law):
    """the crush where the force first passes 3 x its median over the first 70 % of the stroke (the densification knee)"""
    st = law[-2][0]
    f = [b for a, b in law[:-1] if a <= 0.7 * st]
    med = statistics.median(f) if f else law[0][1]
    for a, b in law[:-1]:
        if b > 3.0 * med:
            return a
    return st


def durability(row, laws):
    """life class at the 30 cm design landing (the deepest foot crush of the five landings), landings, a year's stiffness loss,
    the static load, verdict (DEFAULT fail: under 1000 full-energy landings or over 10 % stiffness lost in a year)"""
    sp = row.get("spec", {})

    def law_of(x):                   # each foot's own law (a per-node foot where feet_at gives one), from its spec (E)
        q = (sp.get("feet_at") or {}).get(x[1:]) or sp.get("feet")
        if q is None:
            return laws["today"]["law"]
        from duet.overseer import tpu2_field as TF
        return TF.part(q, "B")["law"]
    order = ["plateau", "densifying", "bottomed"]
    cls, crush, kn, stroke = "plateau", 0.0, None, None
    for c in row["cases"]:
        for f in c["feet"]:
            if not f[0].startswith("XB"):
                continue
            lw = law_of(f[0]); st = lw[-2][0]; k_ = knee(lw)
            c_ = "bottomed" if f[1] >= st - 0.5 else "densifying" if f[1] >= k_ else "plateau"
            if (order.index(c_), f[1]) > (order.index(cls), crush):
                cls, crush, kn, stroke = c_, f[1], k_, st
    if kn is None:
        lw = law_of("XB0"); stroke, kn = lw[-2][0], knee(lw)
    landings, why = LIFE[cls]
    walls = all((sp.get(k) or {}).get("walls", True) for k in ("feet", "tops"))
    yl = YEAR_LOSS["walled" if walls else "open"]
    notes = [why, "softening " + SOFTENING]
    iso = sp.get("iso")
    if iso:
        if iso.get("preload"):
            yl = YEAR_LOSS["iso_preload"]
            notes.append("a preload held by TPU relaxes: printed TPU held stretched lost half its stress in 52 to 92 s (Bruere 2023)")
        elif iso["type"].startswith("tpu"):
            yl = YEAR_LOSS["iso"]
            notes.append("the core hangs on the isolators all the time: compression set 25 to 30 % at 23 C and 45 to 50 % at 70 C "
                         "(BASF 95A grades, 72 h / 24 h), so the sag grows; prop vibration is small strain, under fatigue limits")
        else:
            yl = YEAR_LOSS["iso"]
            notes.append("not TPU (a high-loss elastomer stud): its maker's data, not tested here")
    if sp.get("fuse"):
        notes.append("the fuse is single use: replace it after a landing that crushes it")
    ok = landings >= 1000 and yl <= 10.0
    return dict(cls=cls, crush_mm=round(crush, 2), knee_mm=round(kn, 2), stroke_mm=round(stroke, 2), landings=int(landings),
                year_loss_pct=yl, static_MPa=0.005, verdict="pass" if ok else "fail", notes=notes, tag="E")


def rules(row):
    """the hard rules a candidate meets or breaks (CLAUDE.md): side and front hits at 1.5 m/s, sensors >= 100 Hz, TPU place"""
    out = dict(side_ok=all(w["u"] <= 1.0 for w in row["walls"]), v_side=row["v_side"])
    sp = row.get("spec", {})
    if sp.get("iso"):
        vb = row.get("vib") or {}
        sens = vb.get("sensors") or []
        out["sensors_ok"] = bool(sens) and all(s.get("ok") for s in sens)
        out["sensors"] = sens
        out["iso_modes_hz"] = vb.get("iso_modes_hz")
        out["tpu_isolators"] = sp["iso"]["type"].startswith("tpu")
    else:
        out["sensors_ok"] = True
    out["gate"] = out["side_ok"] and out["sensors_ok"]
    return out


def collect():
    laws = {}
    lj = os.path.join(OUT, "laws.json")
    for x in json.load(open(lj)) if os.path.exists(lj) else []:
        if x["role"] == "B":
            laws[x["id"]] = x
    rows = []
    for p in sorted(glob.glob(os.path.join(OUT, "screen", "*.json"))):
        r = json.load(open(p))
        r["durability"] = durability(r, laws)
        r["rules"] = rules(r)
        r["score"] = round(r["h_land"] / (r["mass_g"] / 1000.0), 2)              # cm of safe drop per kg
        rows.append(r)
    base = next((r for r in rows if r["id"] == "F00"), None)
    ok = [r for r in rows if r["durability"]["verdict"] == "pass" and r["rules"]["gate"]]
    finals = {}
    for p in glob.glob(os.path.join(OUT, "final_*.json")):
        f = json.load(open(p)); finals[f["id"]] = f
    rank = sorted(ok, key=lambda r: -r["score"])
    pick = None
    if rank:
        best = rank[0]["score"]
        near = [r for r in rank if r["score"] >= (1 - TIE) * best]
        pick = min(near, key=lambda r: r["mass_g"])
        ru = [r for r in rank if r["id"] != pick["id"]][:2]
    else:
        ru = []
    slim = lambda r: dict(id=r["id"], family=r["family"], label=r["label"], mass_g=r["mass_g"], h_land=r["h_land"],
                          h_flat=r["h_flat"], h_tilt=r["h_tilt"], worst_case=r["worst_case"], v_side=r["v_side"], score=r["score"],
                          durability=r["durability"]["verdict"], life=r["durability"]["cls"], gate=r["rules"]["gate"],
                          final=(finals.get(r["id"], {}).get("run_v2", {}).get("summary")))
    J = dict(title="Overseer V2: the best TPU shock absorption (5 Dec)", drone="overseer+j (V2 with the joint pick), the top ring bare (Spark 5 Dec)",
             method="duet/overseer/TPU_V2.md", score="safe landing height (cm, lowest of five governing landings) per kg, F",
             baseline=slim(base) if base else None, field=[slim(r) for r in rows],
             pick=dict(slim(pick), spec=pick["spec"], parts=pick["spec"]) if pick else None,
             runners_up=[slim(r) for r in ru], rows=rows, finals=finals, tag="F (grams E, durability E)")
    json.dump(J, open(FIELD, "w"), indent=1, default=float)
    print(f"{len(rows)} rows; pick {pick['id'] if pick else None}; runners-up {[r['id'] for r in ru]}")
    for r in sorted(rows, key=lambda r: -r["score"]):
        print(f"{r['id']:4s} {r['label'][:46]:46s} {r['mass_g']:7.1f} g land {r['h_land']:6.1f} flat {r['h_flat']:6.1f} "
              f"tilt {r['h_tilt']:6.1f} side {r['v_side']:5.2f} {r['durability']['verdict']:4s} {r['durability']['cls']:10s} "
              f"gate {r['rules']['gate']} score {r['score']}")
    return J


if __name__ == "__main__":
    collect()
