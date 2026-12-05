"""estimate.json for a node room smoke (the coordinator, 5 Dec: smoke first, 3 iterations a stage, memory peak, an estimate): from
the smoke's log.txt and summary.json, the seconds an iteration on the coarse warm start and on the run's own grid (M, medians), the
peak memory (M, the process's max RSS), the cases, the build's seconds (M: the smoke's total less its layouts), and the full run's
wall time as a range (E): the coarse warm start 60 to 90 iterations, the run's grid 18 to 24 (the rk2 field's runs at --budget 3,5,6
stopped at 18 to 21), the build as the smoke's, the high end x 1.5 for a busy box. The start rule beside it: free memory over
peak x 1.15 + 1 GB.
    python3 duet/tools/rr_estimate.py runs/duet_scout_topo/B1/rr_skin_smoke_s3
"""
import os, re, sys, json, statistics

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def main():
    d = sys.argv[1] if os.path.isabs(sys.argv[1]) else os.path.join(ROOT, sys.argv[1])
    s = json.load(open(os.path.join(d, "summary.json")))
    secs, cur, lays, cases = [[]], 0, [], None
    for ln in open(os.path.join(d, "log.txt"), errors="ignore"):
        m = re.match(r"it\s+\d+ beta\s+\d+ .* ([\d.]+)s\s*$", ln)
        if m:
            secs[cur].append(float(m.group(1)))
        q = re.search(r"layout: stopped \((\w+)\) at it (\d+), beta (\d+), (\d+) s", ln)
        if q:
            lays.append(dict(stop=q.group(1), its=int(q.group(2)), beta=int(q.group(3)), s=int(q.group(4))))
            secs.append([]); cur += 1
        c = re.search(r"layout: (\d+) load cases", ln)
        if c:
            cases = int(c.group(1))
    st = [x for x in secs if x]
    coarse = statistics.median(st[0]) if len(st) > 1 else None
    fine = statistics.median(st[-1]) if st else None
    build = max(0.0, float(s.get("total_s") or 0) - sum(x["s"] for x in lays))
    lo = (60 * (coarse or 0)) + 18 * (fine or 0) + build
    hi = ((90 * (coarse or 0)) + 24 * (fine or 0) + build) * 1.5
    est = dict(smoke=os.path.relpath(d, ROOT), h=s.get("h"), gen_cm3=s.get("gen_cm3"), cases=cases, caps=s.get("caps"),
               s_per_it_coarse_M=coarse, s_per_it_fine_M=fine, layouts=lays, build_s_M=round(build), smoke_total_s_M=s.get("total_s"),
               peak_gb_M=s.get("peak_gb"), start_when_free_gb=round(float(s.get("peak_gb") or 0) * 1.15 + 1.0, 2),
               full_run_wall_s_E=[round(lo), round(hi)],
               basis="coarse 60 to 90 its, the run's grid 18 to 24 its (--budget 3,5,6), the smoke's build; high x 1.5 for a busy box")
    json.dump(est, open(os.path.join(d, "estimate.json"), "w"), indent=1)
    print(json.dumps(est))


if __name__ == "__main__":
    main()
