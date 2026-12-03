"""A part's full-run estimate from its smoke (runs/duet_scout_topo/<part>/<pass>_smoke/log.txt) -> estimate.json beside it.

  python3 duet/scout/topo_estimate.py [parts...]       (default: every part with a finished smoke)

From the smoke's fine stage: s / iteration before the built hold (the beta-4 stage) and with it (beta 8, 16, 32), the coarse stage's
seconds, the peak memory, and the time outside the iterations (drawn strength, build, gate). The full run (topo/layout.py Settings:
stages of min_stage 10 .. max_stage 35 iterations, the held stages up to hold_stage 50) reads as a range: low = 10 light + 3 x 15 held,
mid = 25 light + 3 x 30 held, high = 35 light + 3 x 50 held, each plus the coarse stage and the fixed time (E, measured rates M).
"""
import os, re, sys, json, glob

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
RUNS = os.path.join(ROOT, "runs", "duet_scout_topo")


def estimate(d):
    log = open(os.path.join(d, "log.txt")).read().splitlines()
    sm = json.load(open(os.path.join(d, "summary.json"))) if os.path.exists(os.path.join(d, "summary.json")) else {}
    coarse_s, fine, peak = 0.0, False, 0.0
    light, held = [], []
    for ln in log:
        m = re.search(r"coarse stage done: \d+ iterations, ([\d.]+) s, peak ([\d.]+) GB", ln)
        if m:
            coarse_s = float(m.group(1)); peak = max(peak, float(m.group(2))); fine = True; continue
        m = re.search(r"memory: peak ([\d.]+) GB", ln)
        if m:
            peak = max(peak, float(m.group(1)))
        if fine and ln.startswith("it "):
            t = re.search(r"([\d.]+)s$", ln.strip()); b = re.search(r"beta\s+(\d+)", ln)
            if t and b:
                (held if (" hold " in ln or int(b.group(1)) > 4) else light).append(float(t.group(1)))
    if not light and not held:
        return None
    lt = sum(light) / len(light) if light else (sum(held) / len(held)) / 3
    ht = sum(held) / len(held) if held else lt * 3
    fixed = max(0.0, float(sm.get("total_s") or 0) - coarse_s - sum(light) - sum(held))
    rng = {k: round(coarse_s + fixed + nl * lt + 3 * nh * ht) for k, (nl, nh) in
           dict(low=(10, 15), mid=(25, 30), high=(35, 50)).items()}
    peak = max(peak, float(sm.get("peak_gb") or 0))
    est = dict(part=sm.get("part") or d.split(os.sep)[-2], h=sm.get("h"), s_per_it_light=round(lt, 2), s_per_it_held=round(ht, 2),
               coarse_s=round(coarse_s, 1), fixed_s=round(fixed), peak_gb=round(peak, 2), wall_s=rng, smoke_total_s=sm.get("total_s"),
               smoke_accepted=sm.get("accepted"), smoke_gate=((sm.get("gate") or {}).get("gate") or {}).get("ok"),
               tags=dict(rates="M (this smoke)", wall="E"))
    json.dump(est, open(os.path.join(d, "estimate.json"), "w"), indent=1)
    return est


def main():
    parts = sys.argv[1:] or sorted({p.split(os.sep)[-2] for p in glob.glob(os.path.join(RUNS, "*", "pass1_smoke", "summary.json"))})
    for p in parts:
        d = os.path.join(RUNS, p, "pass1_smoke")
        if os.path.exists(os.path.join(d, "log.txt")):
            print(json.dumps(estimate(d)))


if __name__ == "__main__":
    main()
