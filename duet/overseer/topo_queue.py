"""The Overseer's topology runs, core first (the landing limit's B1-CS+ socket), on at most 2 slots under the Overseer's own lock:

  flock /tmp/claude-0/heavy_os.lock python3 duet/overseer/topo_queue.py --pass pass1 [--slots 2] [--busy pid]... [part[@scale[@prep]]...] \
      > duet/overseer/topo_runs/_queue_pass1.log 2>&1

Each slot takes the next part and runs its smoke (topo_run.py --smoke, 2 iterations a stage: s per iteration and peak memory; kept
when a smoke of the same setup exists), then its full run with a time limit from the smoke (1.3 x the smoke's time scaled to the
capped iterations, 20 min to --max-s). A part starts only while the free memory is over its peak x 1.15 + 1 GB (the smoke's peak,
or PEAK_E before its smoke), the controller's rule (4 Dec); else it waits for one of this queue's own jobs to end.
"""
import os, sys, json, time, argparse, subprocess

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, HERE)
ORDER = ["core", "head", "carrier", "B1", "B3", "B2", "B0", "B7", "T1", "T2", "T3", "T0", "pod1", "pod2", "RC", "RB", "CML", "CMB",
         "NA", "rearstop"]
PEAK_E = dict(core=6.0, head=6.0, carrier=6.0)       # GB before a smoke (E: the core's smoke 6.03 with its gate; the carrier's 5.0
# in its gate when the box killed it, the finish's 0.25 mm gate sets the peak); any other part 3.0 (E) until its smoke measures it
ENV = dict(os.environ, OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1", MKL_NUM_THREADS="1")
RUNS = os.path.join(HERE, "topo_runs")


def log(s):
    print(time.strftime("%H:%M:%S", time.gmtime()), s, flush=True)


def avail_gb():
    for ln in open("/proc/meminfo"):
        if ln.startswith("MemAvailable"):
            return int(ln.split()[1]) / 1e6
    return 8.0


def setup_hash(p, pas):
    from topo_run import setup_hash as sh
    return sh(os.path.join(HERE, "topo", pas, p))


def smoke_of(p, pas):
    f = os.path.join(RUNS, p, pas + "_smoke", "summary.json")
    if not os.path.exists(f):
        return None
    s = json.load(open(f))
    return s if s.get("setup_hash") == setup_hash(p, pas) and s.get("status") != "refused" else None


def peak_of(p, pas):
    s = smoke_of(p, pas)
    return float(s.get("peak_rss_gb") or s.get("peak_gb") or 3.0) if s else PEAK_E.get(p, 3.0)


def time_limit(p, pas, max_s):
    s = smoke_of(p, pas)
    if not s or not s.get("total_s"):
        return max_s
    from topo_run import PASS_CAPS, PART_CAPS
    caps = dict(PASS_CAPS, **PART_CAPS.get(p, {}))
    k = (6 * caps["max_stage"] + caps["hold_stage"]) / (6 * 2 + 2)
    return int(min(max_s, max(1200, 1.3 * k * float(s["total_s"]))))


def spec(p, tag, gs):
    """a queue entry: part[@gen_scale[@prep]]; a gen_scale other than the queue's gets its own tag g<100 x scale> (1.0: untagged)"""
    bits = p.split("@"); part = bits[0]
    g = float(bits[1]) if len(bits) > 1 and bits[1] else gs
    t = tag if g == gs else ("" if g == 1.0 else f"g{int(round(g * 100))}")
    return part, g, t, "prep" in bits[2:]


def one(p, pas, max_s, tag="", gs=1.0, build=""):
    """a slot's work on one entry: its setup again if asked (topo_prep --only), smoke (unless one of this setup exists), the full run"""
    p, gs, tag, prep = spec(p, tag, gs)
    if prep:
        log(f"{p}: prep"); rc = subprocess.run(["nice", "-n", "15", sys.executable, os.path.join(HERE, "topo_prep.py"), "--pass", pas, "--only", p]
                                               + (["--build", build] if build else []), cwd=ROOT, env=ENV, stdout=subprocess.DEVNULL,
                                               stderr=subprocess.DEVNULL).returncode
        log(f"{p}: prep rc {rc}")
    run = lambda extra: subprocess.run(["nice", "-n", "15", sys.executable, os.path.join(HERE, "topo_run.py"), p, "--pass", pas] + extra,
                                       cwd=ROOT, env=ENV, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode
    if smoke_of(p, pas) is None:
        log(f"{p}: smoke"); rc = run(["--smoke"]); log(f"{p}: smoke rc {rc}")
    s = smoke_of(p, pas)
    if s is None:
        log(f"{p}: no smoke, no full run"); return 1
    while avail_gb() < peak_of(p, pas) * 1.15 + 1.0:
        time.sleep(30)
    tl = time_limit(p, pas, max_s)
    log(f"{p}: full run, time limit {tl} s (smoke {s.get('total_s')} s, peak {peak_of(p, pas)} GB)")
    ex = (["--tag", tag] if tag else []) + (["--gen-scale", str(gs)] if gs != 1.0 else [])
    rc = run(["--time-limit", str(tl)] + ex); log(f"{p}: full rc {rc} {' '.join(ex)}")
    return rc


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("parts", nargs="*")
    ap.add_argument("--pass", dest="pas", default="pass1")
    ap.add_argument("--slots", type=int, default=2)
    ap.add_argument("--max-s", type=int, default=3 * 3600)
    ap.add_argument("--one", help="(internal) one part's smoke and full run")
    ap.add_argument("--tag", default="", help="the full runs' tag (their folder <pass>_<tag>); the smoke is the untagged one")
    ap.add_argument("--gen-scale", type=float, default=1.0, help="passed to topo_run.py (the light runs)")
    ap.add_argument("--build", default="", help="passed to topo_prep.py for an entry with @prep")
    ap.add_argument("--busy", type=int, action="append", default=[], help="pids of this worker's other heavy jobs: each takes a slot while it lives")
    a = ap.parse_args()
    if a.one:
        sys.exit(one(a.one, a.pas, a.max_s, a.tag, a.gen_scale, a.build))
    queue = [p for p in a.parts if p.split("@")[0] in ORDER] if a.parts else list(ORDER)      # the order given, else ORDER
    active = {}
    log(f"queue {queue} pass {a.pas}, slots {a.slots}")
    while queue or active:
        for p, (pr, t0) in list(active.items()):
            if pr.poll() is not None:
                log(f"end {p} rc {pr.returncode} {time.time() - t0:.0f} s"); del active[p]
        busy = sum(1 for pid in a.busy if os.path.exists(f"/proc/{pid}"))
        while queue and len(active) + busy < a.slots:
            p = queue[0]
            need = peak_of(p.split("@")[0], a.pas) * 1.15 + 1.0
            if avail_gb() < need:
                if not active:
                    log(f"{p} waits: {avail_gb():.1f} GB free, needs {need:.1f}")
                break
            queue.pop(0)
            log(f"start {p} ({avail_gb():.1f} GB free, needs {need:.1f})")
            active[p] = (subprocess.Popen([sys.executable, os.path.abspath(__file__), "--pass", a.pas, "--max-s", str(a.max_s), "--one", p, "--tag", a.tag, "--gen-scale", str(a.gen_scale), "--build", a.build],
                                          cwd=ROOT, env=ENV), time.time())
        time.sleep(15)
    log("queue done")


if __name__ == "__main__":
    main()
