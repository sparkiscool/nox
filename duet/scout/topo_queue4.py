"""Pass 4+ queue of the Duet Scout topology runs: each part's smoke (topo_run.py --smoke) then its full run, on a few slots, longest
first, detached:

  nohup nice -n 10 flock /tmp/claude-0/heavy.lock python3 duet/scout/topo_queue4.py --pass pass4 core B3 head ... > runs/duet_scout_topo/_queue_pass4.log 2>&1 &

A part whose smoke is refused, ends with no summary or reads an early fail gets no full run (its setup is fixed first). The full run's
time limit is TL[part] (s, DEFAULT), the engine's own stage limits otherwise (no caps, pass 4). Slots (DEFAULT 3 of the box's 4
cores): a run starts only while the estimated peaks of the running ones and its own, x 1.15, stay under 75 % of the RAM. Extra
arguments after -- go to every topo_run.py call (e.g. --set name=value, --gen-scale 1.1).
"""
import os, sys, json, time, argparse, subprocess, threading

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
RUNS = os.path.join(ROOT, "runs", "duet_scout_topo")
ENV = dict(os.environ, OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1", MKL_NUM_THREADS="1")
ORDER = ["core", "head", "B3", "cradle", "B1", "T0", "T2", "B7", "pod1", "pod2", "B0", "B2", "M1", "M3", "M7", "LEDL1", "LEDL2"]
TL = dict(core=9000, head=4800, B3=4800, cradle=4800, B1=3600)          # s, DEFAULT; every other part TL_DEFAULT
TL_DEFAULT = 3000
PEAK = dict(core=2.5, head=1.5, B3=1.5, cradle=2.0)                     # GB before a smoke reads it (pass 3: core 1.9, others <= 1.6)
lock = threading.Lock()


def log(s):
    with lock:
        print(time.strftime("%H:%M:%S", time.gmtime()), s, flush=True)


def ram_gb():
    for ln in open("/proc/meminfo"):
        if ln.startswith("MemTotal"):
            return int(ln.split()[1]) / 1e6
    return 15.0


def summ(part, run):
    f = os.path.join(RUNS, part, run, "summary.json")
    return json.load(open(f)) if os.path.exists(f) else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("parts", nargs="*")
    ap.add_argument("--pass", dest="pas", default="pass4")
    ap.add_argument("--slots", type=int, default=3)
    ap.add_argument("--no-smoke", action="store_true")
    ap.add_argument("--tag", default="")
    a, extra = ap.parse_known_args()
    extra = [x for x in extra if x != "--"]
    queue = [p for p in ORDER if not a.parts or p in a.parts] + [p for p in a.parts if p not in ORDER]
    active, peaks = {}, {}
    limit = 0.75 * ram_gb()
    log(f"queue {queue}, pass {a.pas}, {a.slots} slots, memory budget {limit:.1f} GB, extra {extra}")
    tagargs = ["--tag", a.tag] if a.tag else []

    def run(p):
        try:
            if not a.no_smoke:
                log(f"{p}: smoke")
                t0 = time.time()
                subprocess.run([sys.executable, os.path.join(HERE, "topo_run.py"), p, "--pass", a.pas, "--smoke"] + tagargs + extra, cwd=ROOT,
                               env=ENV, stdout=subprocess.DEVNULL, stderr=open(os.path.join(RUNS, f"_{p}_{a.pas}_smoke.err"), "w"))
                s = summ(p, a.pas + "_smoke" + ("_" + a.tag if a.tag else ""))
                if not s or s.get("status") in ("refused", "early_fail", "mem_refused"):
                    log(f"{p}: smoke {'wrote no summary' if not s else s.get('status')}: {str((s or {}).get('fail') or '')[:200]}; no full run")
                    return
                with lock:
                    peaks[p] = max(peaks.get(p, 0.0), float(s.get("peak_gb") or 0.0))
                log(f"{p}: smoke {round(time.time() - t0)} s, peak {s.get('peak_gb')} GB, gate {((s.get('gate') or {}).get('gate') or {}).get('ok')}, "
                    f"mass {s.get('mass_drawn_g')} -> {s.get('mass_topo_g')} g, worst {s.get('worst_drawn')} -> {s.get('worst_topo')}, "
                    f"accept_fail {s.get('accept_fail')}")
            tl = TL.get(p, TL_DEFAULT)
            log(f"{p}: full run, time limit {tl} s")
            t0 = time.time()
            subprocess.run([sys.executable, os.path.join(HERE, "topo_run.py"), p, "--pass", a.pas, "--time-limit", str(tl)] + tagargs + extra,
                           cwd=ROOT, env=ENV, stdout=subprocess.DEVNULL, stderr=open(os.path.join(RUNS, f"_{p}_{a.pas}.err"), "w"))
            s = summ(p, a.pas + ("_" + a.tag if a.tag else "")) or {}
            log(f"{p}: full {round(time.time() - t0)} s, accepted {s.get('accepted')}, mass {s.get('mass_drawn_g')} -> {s.get('mass_topo_g')} g, "
                f"worst {s.get('worst_drawn')} -> {s.get('worst_topo')}, mirror {(s.get('mirror') or {}).get('max_mm')}, "
                f"accept_fail {s.get('accept_fail')} {str(s.get('fail') or '')[:160]}")
            subprocess.run([sys.executable, os.path.join(HERE, "topo_index.py")], cwd=ROOT, capture_output=True)
        except Exception as ex:                                    # noqa: BLE001
            log(f"{p}: queue worker error {type(ex).__name__}: {ex}")
        finally:
            with lock:
                active.pop(p, None); peaks.pop(p, None)

    while queue or active:
        if queue and len(active) < a.slots:
            p = queue[0]
            need = PEAK.get(p, 1.2)
            if not active or (sum(peaks.values()) + need) * 1.15 <= limit:
                queue.pop(0)
                with lock:
                    peaks[p] = need
                    active[p] = threading.Thread(target=run, args=(p,), daemon=True)
                log(f"{p}: slot {len(active)} of {a.slots}")
                active[p].start()
                time.sleep(5)
                continue
        time.sleep(15)
    subprocess.run([sys.executable, os.path.join(HERE, "topo_index.py")], cwd=ROOT, capture_output=True)
    log("queue done")


if __name__ == "__main__":
    main()
