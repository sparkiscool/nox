"""A GitHub topo job's own verdict on its result (round 8, 5 Dec), the way round 7 is read: the h 1.0 rating (<out>/rate.json,
topo_rate.py: vm:1.54 on the im element, PCTG, knockdown 0.85, crash SF 1.1) with the print-layer rule at 0.585 (the engine's
across-layer index x 0.5 / 0.585), the split check (rate.json "split": over 2 % of the part joined to no support is a FAIL), and
nox/solid_check.py plain and at erode 1.0 on the print file and on its x-mirror (the twin). Writes <out>/verdict.json.

    python3 duet/overseer/topo_verdict.py duet/overseer/topo_runs/carrier/pass8_g100 carrier
"""
import os, re, sys, json, subprocess
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
FAC = re.compile(r"\[x([0-9.]+), limit ([0-9.]+)\]")
LAYER = 0.5 / 0.585            # the across-layer index read at the landing model's Tsai-Hill Z / XY (NOTES.md, pass5 results)


def gate(path, work):
    """nox/solid_check.py plain and at erode 1.0 on the print file and on its x-mirror"""
    import trimesh
    m = trimesh.load(path, force="mesh")
    m.apply_transform(np.diag([-1.0, 1.0, 1.0, 1.0]))
    if m.volume < 0:
        m.invert()
    mp = os.path.join(work, os.path.basename(path)[:-4] + "_mirror.stl")
    m.export(mp)
    out = {}
    for k, f, ex in (("print", path, []), ("print_e10", path, ["--erode", "1.0"]),
                     ("mirror", mp, []), ("mirror_e10", mp, ["--erode", "1.0"])):
        r = subprocess.run([sys.executable, os.path.join(ROOT, "nox", "solid_check.py"), f] + ex, capture_output=True, text=True, cwd=ROOT)
        ln = ((r.stdout or "").strip().splitlines() or [(r.stderr or "").strip()[-300:]])[-1]
        out[k] = dict(ok=r.returncode == 0, line=ln[:500])
    os.remove(mp)
    return out


def main():
    out, part = sys.argv[1], sys.argv[2]
    od = os.path.join(ROOT, out) if not os.path.isabs(out) else out
    v = dict(part=part, run=os.path.basename(od.rstrip("/")), layer_rule=0.585)
    sj = os.path.join(od, "summary.json")
    s = json.load(open(sj)) if os.path.exists(sj) else {}
    v.update(mass_g=s.get("mass_topo_g"), drawn_g=s.get("mass_drawn_g"), engine=dict(status=s.get("status"), fail=s.get("fail"),
             worst=s.get("worst_topo"), layout_stop=s.get("layout_stop"), hurried=s.get("hurried")))
    rj = os.path.join(od, "rate.json")
    r = json.load(open(rj)) if os.path.exists(rj) else None
    if r is None:
        v.update(rated=False, why="no rate.json (no mesh, or the rating stopped)")
    else:
        rows, fam = [], {}
        for x in r.get("rows") or []:
            m = FAC.search(x.get("case") or "")
            fac, lim = (float(m.group(1)), float(m.group(2))) if m else (1.0, 1.0)
            il, ac = float(x.get("inlayer") or 0.0), float(x.get("across") or 0.0)
            rd = max(il, ac * LAYER)
            row = dict(case=x.get("case"), inlayer=il, across_0585=round(ac * LAYER, 3), reading=round(rd, 3),
                       as_built=round(rd / fac, 3), limit=lim, ok=bool(rd <= 1.0 + 1e-9))
            rows.append(row)
            k = (row["case"] or "").split(" ")[0]
            if k not in fam or rd > fam[k]["reading"]:
                fam[k] = row
        sp = r.get("split") or {}
        worst = max(rows, key=lambda q: q["reading"]) if rows else None
        v.update(rated=True, measure=r.get("measure"), h=r.get("h"), split=sp, split_ok=bool(sp and sp.get("share", 1.0) <= 0.02),
                 rate_fail=r.get("fail"), worst=worst, families={k: dict(reading=q["reading"], as_built=q["as_built"], limit=q["limit"],
                 case=q["case"]) for k, q in fam.items()}, strength_ok=bool(rows) and all(q["ok"] for q in rows) and not r.get("fail"),
                 rows=rows)
    pr = os.path.join(od, f"{part}_print.stl")
    if os.path.exists(pr):
        v["gate"] = gate(pr, od)
        v["gate_ok"] = all(g["ok"] for g in v["gate"].values())
    else:
        v["gate_ok"] = False
    v["passed"] = bool(v.get("rated") and v.get("split_ok") and v.get("strength_ok") and v.get("gate_ok"))
    json.dump(v, open(os.path.join(od, "verdict.json"), "w"), indent=1, default=str)
    w = v.get("worst") or {}
    print(f"VERDICT {part} {v['run']}: {'PASS' if v['passed'] else 'FAIL'}; {v.get('mass_g')} g (drawn {v.get('drawn_g')}); worst "
          f"{w.get('reading')} ({w.get('case')}); split share {(v.get('split') or {}).get('share')}; gate "
          f"{ {k: g['ok'] for k, g in (v.get('gate') or {}).items()} }", flush=True)


if __name__ == "__main__":
    main()
