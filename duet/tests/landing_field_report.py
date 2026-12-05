"""The landing model field as tables (REDO item 1, 4 Dec): reads duet/results/landing_model_field_{scout,overseer}.json (written
by duet/tests/landing_field.py) and writes

  duet/results/landing_model_field.md          every variant against each drone's worst landing height, its case and joint
  duet/results/landing_model_field_table.json  the same rows, for the page (duet/viewer/content_landing_model.py)

Every height is F (frame model). Run from anywhere:
    python3 duet/tests/landing_field_report.py
"""
import json, os, re

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
RES = os.path.join(ROOT, "duet", "results")
DRONES = ("scout", "overseer")

CAP_LABEL = {
    "today": "Today: QS single event, glue 10, bearing 40, layer 0.58 / 0.64, strength rate 1, rods never fail",
    "glue 4": "Glue 4 MPa", "glue 6": "Glue 6 MPa", "glue 8": "Glue 8 MPa",
    "bearing 20": "Bearing 20 MPa", "bearing 30": "Bearing 30 MPa", "bearing 50": "Bearing 50 MPa",
    "layer r 0.45": "Layer factor 0.45 (CF 0.50)", "layer r 0.75": "Layer factor 0.75 (CF 0.80)",
    "layer r 1.0": "Layer factor 1.0 (none)", "layer rule max": "Layer rule max stress (not Tsai-Hill)",
    "layers off": "No layer rule",
    "rods bend": "Rods can fail: bending", "rods buckled": "Rods can fail: bending plus a buckled rod's bow",
    "rods euler": "Rods fail at Euler buckling", "rods crush": "Rods can fail, plus tube wall crush (c 0.10)",
    "rods crush c0.318": "Tube wall crush, harsh (c 0.318)",
    "strength rate 1.2": "Strength impact rate 1.2", "strength rate 1.4": "Strength impact rate 1.4",
    "knock 0.7": "Repeat-landing knock-down 0.7", "bond 3d": "Glue bond length capped at 3 d",
    "v2": "v2 capacities: glue 6, strength rate 1.2 (the pick)", "v2 rods": "v2 with rods able to fail",
    "v2 low": "v2 low: glue 4, bearing 30, rate 1.0", "v2 high": "v2 high: glue 8, rate 1.4",
}


def short_case(c):
    c = c or ""
    m = re.match(r"(flat|tilt\d+ az\d+)", c)
    if m:
        return m.group(1)
    m = re.match(r"corner hit .*? on (\w+)", c)
    if m:
        return "corner " + m.group(1)
    m = re.match(r"one foot (\w+) tilt (\d+)", c)
    if m:
        return f"one foot {m.group(1)} {m.group(2)} deg"
    return c[:28]


def short_check(chk, where=""):
    chk = chk or ""
    if chk.startswith("pullout"):
        return "glue pull-out"
    if chk.startswith("moment"):
        return "socket moment"
    if chk.startswith("side"):
        return "socket side load"
    if chk == "spring capacity":
        return "pack strap" if "velcro" in (where or "") or "strap" in (where or "") else "spring"
    return {"buckled rod stress": "buckled rod", "rod stress": "rod bending", "euler": "Euler buckling",
            "crush_i": "tube wall crush", "crush_j": "tube wall crush", "stress": "printed bar"}.get(chk, chk)


def where_short(w):
    w = w or ""
    if "velcro" in w:
        return "pack strap"
    return w.split(" ")[0][:16]


def cell(r):
    if not r:
        return None
    h = r.get("worst", r.get("h"))
    if h is None:
        return None
    return dict(h=round(float(h), 1), case=short_case(r.get("case")), check=short_check(r.get("check"), r.get("where")),
                where=where_short(r.get("where")), flag=r.get("flag", ""))


def load(d):
    p = os.path.join(RES, f"landing_model_field_{d}.json")
    J = json.load(open(p)) if os.path.exists(p) else {}
    for extra in ("qsrest", "dynvar", "dynland"):        # the tilt sets and bumper rates on the final v2; the dynamic variants
        q = os.path.join(RES, f"landing_model_field_{d}_{extra}.json")
        if os.path.exists(q):
            J.update(json.load(open(q)))
    q = os.path.join(RES, f"landing_model_field_{d}_bumpv2.json")   # B and B_alt under the pick itself (run_v2)
    if os.path.exists(q):
        J["bumpv2"] = json.load(open(q))
    q = os.path.join(RES, f"landing_model_field_{d}_confirm.json")  # every case again at the found worst height
    if os.path.exists(q):
        J["confirm"] = json.load(open(q))
    return J


def confirmed(base, conf):
    """a cell lowered by the confirm pass's added cases (or the base cell, marked confirmed)"""
    if not base or not conf:
        return None
    added = conf.get("added") or []
    w = min(added, key=lambda a: a["h_cm"]) if added else None
    if w and w["h_cm"] < base["h"]:
        return dict(h=w["h_cm"], case=short_case(w["case"]), check=short_check(w["check"], w["where"]),
                    where=where_short(w["where"]), flag="")
    return dict(base)


def rows(J):
    """(group, label, key, {drone: cell})"""
    out = []

    def add(group, label, key, get):
        out.append((group, label, key, {d: cell(get(J[d])) for d in DRONES}))

    for k in CAP_LABEL:
        add("Failure values, quasi-static (today's form)", CAP_LABEL[k], f"qs:{k}", lambda j, k=k: j.get("qs_capsets", {}).get(k))
    for k in ("today", "glue 4", "rods buckled", "v2"):
        add("Effective mass on one-node cases, quasi-static", f"m_eff, {CAP_LABEL[k].split(':')[0]}", f"meff:{k}",
            lambda j, k=k: j.get("qs_meff", {}).get(k))
    for t in ("tilt 10 (faces and feet)", "tilt 30 (faces and feet)", "tilt 45 (faces and feet)"):
        for k in ("today", "glue 4", "v2", "v2 rods"):
            add("Tilt sets, quasi-static", f"{t.split(' (')[0]} deg, {CAP_LABEL[k].split(':')[0]}", f"tilt:{t}:{k}",
                lambda j, t=t, k=k: j.get("qs_tilts", {}).get(t, {}).get(k))
    for r in ("bumper rate 1.0", "bumper rate 1.25", "bumper rate 1.75", "bumper rate 2.0"):
        for k in ("today", "glue 4", "v2", "v2 rods"):
            add("Bumper impact-rate factor, quasi-static (today 1.5)", f"{r}, {CAP_LABEL[k].split(':')[0]}", f"rate:{r}:{k}",
                lambda j, r=r, k=k: j.get("qs_bumper_rate", {}).get(r, {}).get(k))
    for k in CAP_LABEL:
        add("Dynamic with damping (zeta 0.05, mu 0.6, crush returns 50 %, concrete)", CAP_LABEL[k] if k != "today" else
            "Today's failure values", f"dyn:{k}", lambda j, k=k: j.get("dyn_capsets", {}).get(k))
    out.append(("Dynamic with damping (zeta 0.05, mu 0.6, crush returns 50 %, concrete)",
                "The pick, confirmed: every case dropped again at its worst height", "dyn:v2 confirmed",
                {d: confirmed(cell(J[d].get("dyn_capsets", {}).get("v2")), J[d].get("confirm", {}).get("field"))
                 for d in DRONES}))
    names = set()
    for d in DRONES:
        names |= set(J[d].get("dyn_variants", {}).get("variants", {}))
    for nm in sorted(names):
        def g(j, nm=nm):
            dv = j.get("dyn_variants", {})
            v = dv.get("variants", {}).get(nm)
            if not v or v.get("h") is None:
                return None
            last = (v.get("runs") or [[None, None, "", ""]])[-1]
            return dict(h=v["h"], case=dv.get("case"), check=last[2], where=last[3])
        add("Dynamic variants (the pick's failure values, on each drone's dynamic worst case)", nm, f"dynvar:{nm}", g)
    names = set()
    for d in DRONES:
        names |= set(J[d].get("dyn_variants_landing", {}).get("variants", {}))
    for nm in sorted(names):
        def g2(j, nm=nm):
            dv = j.get("dyn_variants_landing", {})
            v = dv.get("variants", {}).get(nm)
            if not v or v.get("h") is None:
                return None
            last = (v.get("runs") or [[None, None, "", ""]])[-1]
            return dict(h=v["h"], case=dv.get("case"), check=last[2], where=last[3])
        add("Dynamic variants on the worst landing case (the Overseer's worst case is a side hit)", nm, f"dynland:{nm}", g2)
    return out


def bump_rows(J):
    """per drone: [(label, B cell, B_alt cell)]"""
    out = {}
    for d in DRONES:
        b = J[d].get("bump", {})
        if not b and not J[d].get("bumpv2"):
            continue
        rr = []
        bv = J[d].get("bumpv2", {})

        def pick(x):
            s = (x or {}).get("summary")
            if not s:
                return None
            chk, _, wh = s["worst_fail"].partition(": ")
            return dict(h=s["worst_cm"], case=short_case(s["worst_case"]), check=short_check(chk, wh), where=where_short(wh), flag="")
        rr.append(("The pick: v2, every case screened dynamically, 3 worst solved", pick(bv.get("B")), pick(bv.get("B_alt"))))
        cf = J[d].get("confirm", {})
        if cf.get("B") or cf.get("B_alt"):
            rr.append(("The pick, confirmed: every case dropped again at its worst height",
                       confirmed(pick(bv.get("B")), cf.get("B")), confirmed(pick(bv.get("B_alt")), cf.get("B_alt"))))
        for k in ("today", "glue 4", "rods buckled", "rods crush", "v2", "v2 rods", "v2 low"):
            rr.append((f"QS, {CAP_LABEL[k].split(':')[0]}", cell(b.get("B", {}).get("qs", {}).get(k)),
                       cell(b.get("B_alt", {}).get("qs", {}).get(k))))
        for rate in ("1.0", "2.0"):
            for k in ("today", "v2"):
                key = f"qs bumper rate {rate}"
                rr.append((f"QS, bumper rate {rate}, {CAP_LABEL[k].split(':')[0]}", cell(b.get("B", {}).get(key, {}).get(k)),
                           cell(b.get("B_alt", {}).get(key, {}).get(k))))
        for k in ("today", "v2"):
            def dmin(x, k=k):
                v = [(vv["h"], kk) for kk, vv in (x.get("dyn") or {}).items() if kk.endswith("| " + k)]
                if not v:
                    return None
                h, kk = min(v)
                return dict(h=round(h, 1), case=short_case(kk.split(" | ")[0]), check="", where="", flag="")
            rr.append((f"Dynamic, {CAP_LABEL[k].split(':')[0]} (two worst QS cases)", dmin(b.get("B", {})), dmin(b.get("B_alt", {}))))
        ch = json.load(open(os.path.join(ROOT, "duet", "bumpers", "print_v2", "choice.json")))[d]
        form = lambda x: (f"hex {x['kind']} " + (f"R{x['R']} H{x['H']}" if x["kind"] == "dome" else f"a{x['a']} H{x['H']}")  # noqa: E731
                          + f", infill {x['rho']}")
        out[d] = dict(rows=rr, forms={k: form(ch[k]) for k in ("B", "B_alt")})
    return out


def fmt(c):
    if not c:
        return "n/a"
    s = f"{c['h']:.1f}{c.get('flag') or ''}"
    det = ", ".join(x for x in (c["case"], c["check"], c["where"]) if x)
    return f"{s} ({det})" if det else s


def main():
    J = {d: load(d) for d in DRONES}
    R = rows(J)
    L = ["# Landing model field (F)", "",
         "Each drone's worst landing height in cm over its case set, with the case, the check and the joint that fails first. "
         "Made by `duet/tests/landing_field_report.py` from `duet/results/landing_model_field_{scout,overseer}.json` "
         "(`duet/tests/landing_field.py`). Method and pick: `duet/LANDING_MODEL.md`. Every height F; < under the dynamic "
         "ladder (extrapolated through the origin), > over it.", ""]
    grp = None
    for g, label, key, c in R:
        if c["scout"] is None and c["overseer"] is None:
            continue
        if g != grp:
            L += ["", f"## {g}", "", "| Variant | Scout worst cm | Overseer worst cm |", "|---|---|---|"]
            grp = g
        L.append(f"| {label} | {fmt(c['scout'])} | {fmt(c['overseer'])} |")
    B = bump_rows(J)
    for d, b in B.items():
        L += ["", f"## Bumpers B against B_alt, {d.capitalize()}", "",
              f"B: {b['forms'].get('B', '')}; B_alt: {b['forms'].get('B_alt', '')}", "",
              "| Model | B worst cm | B_alt worst cm | Pick |", "|---|---|---|---|"]
        for label, cb, ca in b["rows"]:
            pk = "" if not (cb and ca) else ("B" if cb["h"] > ca["h"] + 0.05 else "B_alt" if ca["h"] > cb["h"] + 0.05 else "tie")
            L.append(f"| {label} | {fmt(cb)} | {fmt(ca)} | {pk} |")
    for d in DRONES:
        dc = J[d].get("dyn_cases", {})
        if dc:
            L += ["", f"## Dynamic ladders, {d.capitalize()} (today's failure values)", "",
                  "| Case | QS cm | Heights cm | Peak utilisation | Dynamic cm |", "|---|---|---|---|---|"]
            for c, v in dc.items():
                L.append(f"| {short_case(c)} | {v['qs_today']} | {', '.join(str(h) for h in v['ladder'])} | "
                         f"{', '.join(f'{u:.2f}' for u in v['util_today'])} | {v['per_capset']['today']['h']}"
                         f"{v['per_capset']['today'].get('flag', '')} |")
    open(os.path.join(RES, "landing_model_field.md"), "w").write("\n".join(L) + "\n")
    tab = dict(rows=[dict(group=g, label=label, key=key, **c) for g, label, key, c in R], bump=B)
    json.dump(tab, open(os.path.join(RES, "landing_model_field_table.json"), "w"), indent=1)
    print("wrote landing_model_field.md,", len(R), "rows")


if __name__ == "__main__":
    main()
