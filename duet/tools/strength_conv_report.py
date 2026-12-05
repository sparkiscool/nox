"""Compare the strength measures of strength_conv.py jobs (<dir>/conv.json): per job, element and measure, the governing case's
value at each h, its reference (the finest grid; Richardson over the three finest when they converge monotonically), the
deviation at h 1.0 and at h 1.2 from it, and whether the two finest grids agree within 5 %. Then each measure's worst deviation
over the jobs, so the measure that is grid-independent from about h 1.0 reads first.
    python3 duet/tools/strength_conv_report.py <dir> [<dir> ...] [--out report.json]"""
import os
import sys
import json
import math
import argparse


def richardson(hs, vs):
    """the extrapolated value from the three finest (h1 > h2 > h3) when the differences shrink with one sign, else None"""
    if len(hs) < 3:
        return None, None
    (h1, v1), (h2, v2), (h3, v3) = list(zip(hs, vs))[-3:]
    d1, d2 = v2 - v1, v3 - v2
    if d1 == 0 or d2 == 0 or d1 * d2 < 0 or abs(d2) >= abs(d1):
        return None, None
    # equal ratio approximately: p from the two differences on the geometric mean ratio
    r = math.sqrt((h1 / h2) * (h2 / h3))
    p = math.log(abs(d1 / d2)) / math.log(r)
    return v3 + d2 / ((h2 / h3) ** p - 1.0), p


def job_table(R):
    out = {}
    names = R.get("cases") or []
    grids = R.get("grids", {})
    hs = sorted((float(k) for k in grids), reverse=True)
    els = sorted({e for g in grids.values() for e in g})
    for el in els:
        for m in R["measures"]:
            best = None
            for nm in names:
                ser = [(h, grids[f"{h:g}"][el]["rows"][nm][m]) for h in hs
                       if el in grids[f"{h:g}"] and nm in grids[f"{h:g}"][el].get("rows", {})
                       and grids[f"{h:g}"][el]["rows"][nm][m] is not None]
                if len(ser) < 2:
                    continue
                fh, fv = zip(*ser)
                rich, p = richardson(fh, fv)
                ref = fv[-1]
                rec = dict(case=nm, h=list(fh), v=list(fv), finest=fh[-1], ref=ref, rich=rich, p=p,
                           two_finest=abs(fv[-1] / fv[-2] - 1.0) if fv[-2] else None)
                for hh in (1.0, 1.2, 0.8):
                    if hh in fh and ref:
                        rec[f"dev_{hh:g}"] = fv[fh.index(hh)] / ref - 1.0
                if best is None or ref > best["ref"]:
                    best = rec
            if best:
                out.setdefault(el, {})[m] = best
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dirs", nargs="+")
    ap.add_argument("--out", default="")
    a = ap.parse_args()
    jobs = {}
    for d in a.dirs:
        f = os.path.join(d, "conv.json")
        if os.path.exists(f):
            jobs[d.rstrip("/").split("/")[-1]] = job_table(json.load(open(f)))
    agg = {}
    for j, T in jobs.items():
        for el, M in T.items():
            for m, r in M.items():
                g = agg.setdefault(el, {}).setdefault(m, dict(dev1=[], dev12=[], conv=[], jobs=[]))
                g["jobs"].append(j)
                g["dev1"].append(r.get("dev_1"))
                g["dev12"].append(r.get("dev_1.2"))
                g["conv"].append(r.get("two_finest"))
    lines = []
    for el, M in agg.items():
        rk = []
        for m, g in M.items():
            d1 = [abs(x) for x in g["dev1"] if x is not None]
            c = [x for x in g["conv"] if x is not None]
            rk.append((max(d1) if d1 else 9, m, max(d1) if d1 else None, max(c) if c else None))
        for _, m, d1, c in sorted(rk):
            lines.append(f"{el:3s} {m:10s} worst |dev at h 1.0| {d1 if d1 is None else round(d1, 3)}  worst two-finest change "
                         f"{c if c is None else round(c, 3)}")
    print("\n".join(lines))
    for j, T in jobs.items():
        print(f"\n== {j}")
        for el, M in T.items():
            for m in ("peak", "peak_sub", "skin1", "pm:0.5", "vm:1.54", "vmc:1.54", "hsv:1.0", "pct:99.9"):
                r = M.get(m)
                if r:
                    print(f"  {el} {m:9s} " + " ".join(f"{h:g}:{v:.3g}" for h, v in zip(r["h"], r["v"]))
                          + f"  rich {None if r['rich'] is None else round(r['rich'], 3)}  [{r['case'][:40]}]")
    if a.out:
        json.dump(dict(jobs=jobs, agg=agg, lines=lines), open(a.out, "w"), indent=1, default=float)


if __name__ == "__main__":
    main()
