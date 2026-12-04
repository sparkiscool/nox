"""The Overseer's topology runs, core first (the landing limit's B1-CS+ socket), on at most 2 slots under the Overseer's own lock:

  flock /tmp/claude-0/heavy_os.lock python3 duet/overseer/topo_queue.py --pass pass1 [--slots 2] [--busy pid]... [parts...] \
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
PEAK_E = dict(core=4.0, head=3.0, carrier=3.0)       # GB before a smoke (E: the Scout's core smoke held 3.4 GB)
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
    return float(s.get("peak_rss_gb") or s.get("peak_gb") or 1.5) if s else PEAK_E.get(p, 1.5)


def time_limit(p, pas, max_s):
    s = smoke_of(p, pas)
    if not s or not s.get("total_s"):
        return max_s
    from topo_run import PASS_CAPS, PART_CAPS
    caps = dict(PASS_CAPS, **PART_CAPS.get(p, {}))
    k = (6 * caps["max_stage"] + caps["hold_stage"]) / (6 * 2 + 2)
    return int(min(max_s, max(1200, 1.3 * k * float(s["total_s"]))))


def one(p, pas, max_s):
    """a slot's work on one part: smoke (unless one of this setup exists), then the full run"""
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
    rc = run(["--time-limit", str(tl)]); log(f"{p}: full rc {rc}")
    return rc


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("parts", nargs="*")
    ap.add_argument("--pass", dest="pas", default="pass1")
    ap.add_argument("--slots", type=int, default=2)
    ap.add_argument("--max-s", type=int, default=3 * 3600)
    ap.add_argument("--one", help="(internal) one part's smoke and full run")
    ap.add_argument("--busy", type=int, action="append", default=[], help="pids of this worker's other heavy jobs: each takes a slot while it lives")
    a = ap.parse_args()
    if a.one:
        sys.exit(one(a.one, a.pas, a.max_s))
    queue = [p for p in ORDER if not a.parts or p in a.parts]
    active = {}
    log(f"queue {queue} pass {a.pas}, slots {a.slots}")
    while queue or active:
        for p, (pr, t0) in list(active.items()):
            if pr.poll() is not None:
                log(f"end {p} rc {pr.returncode} {time.time() - t0:.0f} s"); del active[p]
        busy = sum(1 for pid in a.busy if os.path.exists(f"/proc/{pid}"))
        while queue and len(active) + busy < a.slots:
            p = queue[0]
            need = peak_of(p, a.pas) * 1.15 + 1.0
            if avail_gb() < need:
                if not active:
                    log(f"{p} waits: {avail_gb():.1f} GB free, needs {need:.1f}")
                break
            queue.pop(0)
            log(f"start {p} ({avail_gb():.1f} GB free, needs {need:.1f})")
            active[p] = (subprocess.Popen([sys.executable, os.path.abspath(__file__), "--pass", a.pas, "--max-s", str(a.max_s), "--one", p],
                                          cwd=ROOT, env=ENV), time.time())
        time.sleep(15)
    log("queue done")


if __name__ == "__main__":
    main()
