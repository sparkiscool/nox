"""T1 mass and CG, T2 propulsion: the same code on a baseline manifest and a Duet manifest.

T1 (mass and CG, pack in). The repo's own tools/system_check.py (read-only import): load_part() for every part (mesh, box,
cylinder, sphere, in its pose), mass_cg() (mass_g where given, else mesh volume x the repo density; cg where given, else the
mesh's centre of mass), balance() (the CG offset from cg_ref split along / across thrust_axis). Two additions, both reported:
  - mass_extras: an optional manifest list [{"name", "mass_g", "at": [x, y, z], "tag"}] for what has no mesh (glue, screws,
    leads). Scout v5's own balance counts five such items (tools/scout_v5_shape.py EXTRAS, 36.5 g); the baseline manifest copy
    carries them so the numbers are the repo's (832 g, CG (+0.6, -0.1, -0.7)).
  - cg frame check: system_check.mass_cg applies a part's pose to its "cg". Where a part's posed cg falls outside its own
    posed mesh (bounds + 2 mm) while the cg as written falls inside, the cg was written in the drone frame already (the
    Overseer's mirrored arm 3 / 4 and right-side parts: the repo's tool puts them on the left, 14.6 mm of false offset).
    T1 then uses the cg as written and lists the part; the repo-method value is reported beside it.
  cg_ref and thrust_axis from the manifest; without cg_ref, the mean of the manifest's props centres; without either, the
  origin. Tags: the repo's (mass E when any part mass is E).

T2 (propulsion, hover). Data, not code: tests/motor_tables.json (from duet/research/propulsion_and_parts.md 1.0 to 1.2). The
manifest's "propulsion" block {"motor", "kv", "prop", "cells", "pack_mAh", "pack_Wh", optional "chemistry" (lipo | li-ion),
"table", "n_motors", "avionics_W", "cage_thrust_factor", "max_thrust_g"} picks a table. Method (the research's):
  thrust a motor T = AUW x cage factor / n; power a motor P = a T^b x low-throttle factor (a fitted on the table rows, b the
  research's exponent); pack power = n P + avionics; pack current = pack power / (cells x V_cell); hover time = usable x Wh /
  pack power; rpm from g = c rpm^2 (c from the table's rpm rows); throttle = rpm / (0.95 KV V_nominal) (no kv: the table's
  own KV, flagged kv_assumed; by_kv lists every option); T/W = n Tmax /
  (AUW x cage factor), Tmax a motor by KV (+- the table's error). Rotor excitation from the hover and full-thrust rpm: 1P and
  blade pass (Hz) for T5. Every T2 number is E.
Run alone: python3 duet/tests/propulsion.py <assembly.json>
"""
import os
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")
import sys, json, math, io, contextlib
import numpy as np

REPO = "/home/claude/sparkiscool/noxen"
HERE = os.path.dirname(os.path.abspath(__file__))
TABLES = os.path.join(HERE, "motor_tables.json")


def _sc():
    for p in (os.path.join(REPO, "tools"), REPO):
        if p not in sys.path:
            sys.path.insert(0, p)
    with contextlib.redirect_stdout(io.StringIO()):
        import system_check as sc
    return sc


def tv(v, tag, **kw):
    d = dict(value=v, tag=tag); d.update(kw); return d


def _rnd(x, n=2):
    return np.round(np.asarray(x, float), n).tolist() if np.ndim(x) else round(float(x), n)


# ---------------------------------------------------------------- T1
def t1(manifest_path, manifest=None):
    sc = _sc()
    man = manifest or json.load(open(manifest_path))
    base = os.path.dirname(os.path.abspath(manifest_path))
    parts = man["parts"]
    loaded = [sc.load_part(p, base) for p in parts]
    meshes = [m for m, _ in loaded]
    repo = sc.mass_cg(parts, meshes)
    rows, fixes = [], []
    for p, m, r in zip(parts, meshes, repo["parts"]):
        r = dict(r)
        if "cg" in p and p.get("pose") is not None:
            raw = np.asarray(p["cg"], float); posed = np.asarray(r["_c"], float)
            lo, hi = m.bounds[0] - 2.0, m.bounds[1] + 2.0
            inside = lambda c: bool(np.all(c >= lo) and np.all(c <= hi))
            if np.linalg.norm(raw - posed) > 1e-6 and not inside(posed) and inside(raw):
                r["_c"] = raw; r["cg"] = _rnd(raw); fixes.append(p["name"])
        rows.append(r)
    extras = []
    for e in man.get("mass_extras", []) or []:
        c = np.asarray(e["at"], float); g = float(e["mass_g"])
        rows.append(dict(name=e["name"], mass_g=round(g, 2), cg=_rnd(c), tag=e.get("tag", "E"), swap=bool(e.get("swap")), _g=g, _c=c))
        extras.append(dict(name=e["name"], mass_g=g))
    M = sum(r["_g"] for r in rows); cg = sum(r["_g"] * r["_c"] for r in rows) / M
    ax = np.asarray(man.get("thrust_axis", [0, 0, 1]), float)
    if "cg_ref" in man:
        ref, ref_from = np.asarray(man["cg_ref"], float), "manifest cg_ref"
    elif man.get("props"):
        ref, ref_from = np.mean([np.asarray(p["centre"], float) for p in man["props"]], 0), "mean of the props' centres"
    else:
        ref, ref_from = np.zeros(3), "origin (no cg_ref, no props)"
    tol = float(man.get("cg_tol_mm", 3.0))
    bal = sc.balance(rows, ref, ax, tol, gate_no_swap=man.get("balance_no_swap_gate", True))
    bal_repo = sc.balance(repo["parts"], ref, ax, tol, gate_no_swap=man.get("balance_no_swap_gate", True))
    tag = sc.tag_of([r["tag"] for r in rows])
    allc = bal["cases"]["all"]
    out = dict(
        mass_g=tv(round(M, 1), tag, note=f"{len(parts)} parts" + (f" + {len(extras)} mass_extras ({sum(e['mass_g'] for e in extras):.1f} g)" if extras else "")),
        cg=tv(_rnd(cg), tag),
        cg_ref=tv(_rnd(ref), "C", source=ref_from), thrust_axis=_rnd(ax / np.linalg.norm(ax), 4),
        cg_offset_horizontal_mm=tv(allc["horizontal_mm"], tag, tol_mm=tol, pass_=allc["pass_"]),
        cg_offset_axial_mm=tv(allc["axial_mm"], tag),
        no_swap=bal["cases"].get("no_swap"),
        cg_frame_fixes=fixes,
        repo_method=dict(mass_g=repo["mass_g"], cg=repo["cg"], horizontal_mm=bal_repo["worst_horizontal_mm"],
                         note="tools/system_check.py mass_cg + balance as they stand (pose applied to every cg, no mass_extras)"),
        heaviest=[dict(name=r["name"][:70], mass_g=round(r["_g"], 1), cg=_rnd(r["_c"], 1)) for r in sorted(rows, key=lambda r: -r["_g"])[:8]])
    return out


# ---------------------------------------------------------------- T2
def load_tables(path=TABLES):
    return json.load(open(path))


def pick_table(prop, data):
    T = data["tables"]
    if prop.get("table"):
        return prop["table"], T[prop["table"]]
    mot, pr = str(prop.get("motor", "")).lower(), str(prop.get("prop", "")).lower()
    for k, t in T.items():
        if any(w in mot for w in t["match"]["motor"]) and any(w in pr for w in t["match"]["prop"]):
            return k, t
    raise KeyError(f"no motor table matches motor '{prop.get('motor')}' prop '{prop.get('prop')}': add one to {TABLES} or give propulsion.table")


def power_fit(t):
    pf = t["power_fit"]; b = float(pf["exponent"])
    rows = [r for r in t["rows"] if pf.get("g_min", 0) <= r["g"] <= pf.get("g_max", 1e9)]
    a = math.exp(np.mean([math.log(r["W"]) - b * math.log(r["g"]) for r in rows]))
    return a, b, float(pf.get("low_throttle_factor", 1.0))


def rpm_c(t):
    rr = t.get("rpm_rows") or [r for r in t["rows"] if r.get("rpm")]
    return float(np.mean([r["g"] / r["rpm"] ** 2 for r in rr]))


def max_thrust(t, prop, kv):
    if prop.get("max_thrust_g"):
        return float(prop["max_thrust_g"]), "manifest propulsion.max_thrust_g"
    if "max_thrust_g_per_motor_by_kv" in t:
        d = t["max_thrust_g_per_motor_by_kv"]
        if kv is None:
            return None, "KV not given"
        if str(int(kv)) in d:
            return float(d[str(int(kv))]), f"table, {int(kv)} KV"
        ks = sorted(int(k) for k in d)
        return float(np.interp(kv, ks, [d[str(k)] for k in ks])), f"table, interpolated at {kv} KV"
    return float(t["max_thrust_g_per_motor"]), "table"


def hover(t, auw_g, n, cage, avionics_W, V_nom, Wh, usable, kv):
    a, b, lf = power_fit(t)
    T = auw_g * cage / n
    P = a * T ** b * lf
    Ptot = n * P + avionics_W
    c = rpm_c(t); rpm = math.sqrt(T / c)
    Vf = t.get("throttle_rule", {}).get("V_fraction", 0.95)
    thr = rpm / (Vf * kv * V_nom) if kv else None
    return dict(thrust_g_per_motor=T, W_per_motor=P, W_pack=Ptot, A_pack=Ptot / V_nom, A_per_motor=P / V_nom,
                hover_min=usable * Wh / Ptot * 60.0, rpm=rpm, throttle=thr, g_per_W=T / P,
                below_table=bool(T < t["power_fit"].get("g_min", 0)))


def t2(manifest, mass_g, tables=None):
    data = tables or load_tables()
    prop = manifest.get("propulsion")
    if not prop:
        return dict(applies=False, note="the manifest has no propulsion block")
    key, t = pick_table(prop, data)
    chem = str(prop.get("chemistry", "lipo")).lower()
    ch = data["chemistry"].get(chem, data["chemistry"]["lipo"])
    cells = int(prop["cells"]); V_nom = cells * ch["V_cell"]
    Wh = float(prop.get("pack_Wh") or cells * ch["V_cell"] * float(prop["pack_mAh"]) / 1000.0)
    n = int(prop.get("n_motors") or len(manifest.get("props", [])) or 4)
    dflt = t.get("defaults", {})
    cage = float(prop.get("cage_thrust_factor", dflt.get("cage_thrust_factor", 1.0)))
    av = float(prop.get("avionics_W", dflt.get("avionics_W", 0.0)))
    kv = prop.get("kv"); kv_assumed = False
    if kv is None and t.get("table_kv"):
        kv, kv_assumed = t["table_kv"], True                                     # the table's own KV (the repo sizes the Scout for it)
    h = hover(t, mass_g, n, cage, av, V_nom, Wh, ch["usable"], kv)
    Tmax, tsrc = max_thrust(t, prop, kv)
    err = float(t.get("max_thrust_rel_err", 0.0))
    c = rpm_c(t); blades = t.get("excitation_hz", {}).get("blades", 2)
    out = dict(table=key, motor=t["motor"], prop=t["prop"], kv=kv, kv_assumed=kv_assumed, cells=cells, chemistry=chem, n_motors=n,
               pack_Wh=tv(round(Wh, 2), "E"), V_nominal=V_nom, cage_thrust_factor=cage, avionics_W=av, auw_g=round(mass_g, 1),
               hover_thrust_g_per_motor=tv(round(h["thrust_g_per_motor"], 1), "E"),
               hover_W_per_motor=tv(round(h["W_per_motor"], 1), "E"),
               hover_power_W=tv(round(h["W_pack"], 1), "E"),
               hover_current_A=tv(round(h["A_pack"], 2), "E", per_motor_A=round(h["A_per_motor"], 2)),
               hover_time_min=tv(round(h["hover_min"], 2), "E", usable=ch["usable"]),
               hover_rpm=tv(round(h["rpm"]), "E"),
               hover_throttle=tv(None if h["throttle"] is None else round(h["throttle"], 3), "E"),
               hover_g_per_W=tv(round(h["g_per_W"], 2), "E"),
               hover_below_table=h["below_table"],
               source=t["source"])
    if Tmax is not None:
        TW = n * Tmax / (mass_g * cage)
        out.update(max_thrust_g_per_motor=tv(Tmax, "E", source=tsrc, rel_err=err),
                   thrust_to_weight=tv(round(TW, 2), "E", low=round(TW * (1 - err), 2), high=round(TW * (1 + err), 2)),
                   max_auw_g_TW2=tv(round(n * Tmax / (2.0 * cage)), "E"), max_auw_g_TW2_5=tv(round(n * Tmax / (2.5 * cage)), "E"))
        rpm_max = math.sqrt(Tmax / c)
    else:
        out.update(thrust_to_weight=tv(None, "E", note="KV not given: see by_kv"))
        rpm_max = None
    if "max_thrust_g_per_motor_by_kv" in t:
        bk = {}
        for k, Tm in t["max_thrust_g_per_motor_by_kv"].items():
            hk = hover(t, mass_g, n, cage, av, V_nom, Wh, ch["usable"], float(k))
            bk[k] = dict(thrust_to_weight=round(n * Tm / (mass_g * cage), 2), hover_throttle=round(hk["throttle"], 3))
        out["by_kv"] = bk
        if kv_assumed:
            out["kv_note"] = f"KV not given in the manifest: T/W and throttle at the table's {kv} KV (by_kv lists every option)"
    f1 = h["rpm"] / 60.0
    out["excitation_hz"] = tv(dict(hover_1P=round(f1, 1), hover_blade_pass=round(blades * f1, 1),
                                   max_1P=None if rpm_max is None else round(rpm_max / 60.0, 1),
                                   max_blade_pass=None if rpm_max is None else round(blades * rpm_max / 60.0, 1), blades=blades,
                                   research_bands=t.get("excitation_hz")), "E")
    return out


if __name__ == "__main__":
    p = sys.argv[1]
    man = json.load(open(p))
    r1 = t1(p, man)
    r2 = t2(man, r1["mass_g"]["value"])
    print(json.dumps(dict(T1={k: v for k, v in r1.items() if k != "heaviest"}, T2=r2), indent=1, default=float)[:4000])
