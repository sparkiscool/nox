"""Pass 4+ queue of the Duet Scout topology runs: each part's smoke (topo_run.py --smoke) then its full run, on a few slots, longest
first, detached:

  nohup nice -n 10 flock /tmp/claude-0/heavy.lock python3 duet/scout/topo_queue4.py --pass pass4 core B3 head ... > runs/duet_scout_topo/_queue_pass4.log 2>&1 &

A part whose smoke is refused, ends with no summary or reads an early fail gets no full run (its setup is fixed first). The full run's
time limit is TL[part] (s, DEFAULT), the engine's own stage limits otherwise (no caps, pass 4). Slots (DEFAULT 3 of the box's 4
cores): a run starts only while the estimated peaks of the running ones and its own, x 1.15, stay under 75 % of the RAM. Extra
arguments after -- go to every topo_run.py call (e.g. --set name=value, --gen-scale 1.1). An item may name its own pass and
arguments, part@pass or part@pass@--gen-scale=1.1 (comma-separated arguments; --smoke-only: no full run); topo_run.py processes this queue did not start count
against the slots (a queue restarted while the last one's runs finish).

Box share (4 Dec, the coordinator: the Overseer's queue takes the other 2 cores): --slots 2, and a part starts (its smoke, or its full run
after the smoke) only while MemAvailable exceeds its smoke peak (PEAK before a smoke) x 1.15 + 1 GB. An item's --await-smoke: its smoke
was started by an earlier queue; wait for it to end and go on from its summary (no new smoke). A smoke whose gate FAIL is a neck
joined over under 1 mm2 counts as drawn bodies still unjoined (pass 8 B3: 1850 mm3 on 0.1 mm2), so the full run goes ahead. An item's
--peak=GB raises its full run's memory check to that peak (a build that needs more than its smoke's layout read). Every start also
waits for DISK_MIN_GB (3) of free disk. An item's --resume goes to topo_run.py (a run cut off goes on from its checkpoints).
"""
import os, sys, json, time, argparse, subprocess, threading

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
RUNS = os.path.join(ROOT, "runs", "duet_scout_topo")
ENV = dict(os.environ, OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1", MKL_NUM_THREADS="1")
ORDER = ["core", "head", "B3", "cradle", "B1", "T0", "T2", "B7", "pod1", "pod2", "B0", "B2", "M1", "M3", "M7", "LEDL1", "LEDL2"]
TL = dict(core=9000, head=4800, B3=4800, cradle=4800, B1=3600, R0=7200)  # s, DEFAULT; every other part TL_DEFAULT (R0: ~360 s an iteration)
TL_DEFAULT = 3000
PEAK = dict(core=2.6, head=1.5, B3=1.5, cradle=2.4, R0=3.6)                     # GB before a smoke reads it (pass 3: core 1.9, others <= 1.6)
lock = threading.Lock()


def log(s):
    with lock:
        print(time.strftime("%H:%M:%S", time.gmtime()), s, flush=True)


def ram_gb():
    for ln in open("/proc/meminfo"):
        if ln.startswith("MemTotal"):
            return int(ln.split()[1]) / 1e6
    return 15.0


def mem_avail_gb():
    for ln in open("/proc/meminfo"):
        if ln.startswith("MemAvailable"):
            return int(ln.split()[1]) / 1e6
    return 0.0


DISK_MIN_GB = 3.0     # 4 Dec, the coordinator: at least 3 GB of disk free before each start (core a3 died at 19:56Z on a checkpoint
#                       write when the box's disk budget ran out)


def disk_free_gb(path="/"):
    st = os.statvfs(path)
    return st.f_bavail * st.f_frsize / 1e9


def wait_mem(p, peak, log_):
    """block until MemAvailable > peak x 1.15 + 1 GB (the box is shared with the Overseer's queue) and the disk has DISK_MIN_GB free"""
    said = saidd = False
    while mem_avail_gb() <= peak * 1.15 + 1.0 or disk_free_gb() < DISK_MIN_GB:
        if mem_avail_gb() <= peak * 1.15 + 1.0 and not said:
            log_(f"{p}: waiting for memory ({mem_avail_gb():.1f} GB free, needs {peak * 1.15 + 1.0:.1f})"); said = True
        if disk_free_gb() < DISK_MIN_GB and not saidd:
            log_(f"{p}: waiting for disk ({disk_free_gb():.1f} GB free, needs {DISK_MIN_GB:.1f})"); saidd = True
        time.sleep(30)


def tiny_neck(s):
    """the smoke's gate FAIL is a neck joined over under 1 mm2: drawn bodies a full run joins"""
    import re
    line = ((s or {}).get("gate") or {}).get("gate", {}).get("line", "")
    j = [float(x) for x in re.findall(r"'joint_mm2': ([0-9.]+)", line)]
    return bool(j) and min(j) < 1.0


def summ(part, run):
    f = os.path.join(RUNS, part, run, "summary.json")
    return json.load(open(f)) if os.path.exists(f) else None


def conn_unmet(part, run):
    """the run's connectivity row still above its limit at the end (the layout meta in result.json): a smoke's 8 iterations
    leave drawn bodies unjoined that a full run joins (pass 5 head 715 -> 20, cradle -> 19.8; pass 6 B3 smoke 521, two bodies)"""
    f = os.path.join(RUNS, part, run, "result.json")
    if not os.path.exists(f):
        return False
    txt = open(f).read()
    import re
    last = re.findall(r'"conn_last": ([0-9.eE+-]+)', txt)
    lim = re.findall(r'"conn_ratio": ([0-9.eE+-]+)', txt)
    return bool(last and lim and float(last[-1]) > float(lim[-1]))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("parts", nargs="*")
    ap.add_argument("--pass", dest="pas", default="pass4")
    ap.add_argument("--slots", type=int, default=3)
    ap.add_argument("--no-smoke", action="store_true")
    ap.add_argument("--tag", default="")
    a, extra = ap.parse_known_args()
    extra = [x for x in extra if x != "--"]
    items = {}
    for it in a.parts:
        f = it.split("@")
        items[f[0]] = (f[1] if len(f) > 1 and f[1] else a.pas, [x.replace("=", " ", 1).split(" ") for x in f[2].split(",")] if len(f) > 2 else [])
    names = list(items) if items else list(ORDER)
    queue = names if a.parts else list(ORDER)          # named items run in the order given (core and B3 last, 3 Dec)
    for p in queue:
        items.setdefault(p, (a.pas, []))
    active, peaks = {}, {}
    limit = 0.75 * ram_gb()
    log(f"queue {queue}, pass {a.pas}, {a.slots} slots, memory budget {limit:.1f} GB, extra {extra}")
    tagargs = ["--tag", a.tag] if a.tag else []

    def run(p):
        pas, own = items[p]
        own = [x for kv in own for x in kv]
        smoke_only = "--smoke-only" in own                 # an item's own --smoke-only: its smoke and no full run (a part whose
        own = [x for x in own if x != "--smoke-only"]      # geometry is about to change: core and B3 while the rod pass runs)
        no_smoke = a.no_smoke or "--no-smoke" in own       # an item's own --no-smoke and --tag=X (3 Dec: one queue, so one memory
        own = [x for x in own if x != "--no-smoke"]        # budget, for runs resumed under different tags after the restart)
        await_smoke = "--await-smoke" in own
        own = [x for x in own if x != "--await-smoke"]
        tagargs = ["--tag", a.tag] if a.tag else []
        tag = a.tag
        if "--tag" in own:
            i = own.index("--tag")
            tag = own[i + 1]
            tagargs = ["--tag", tag]
            own = own[:i] + own[i + 2:]
        peak_own = None                                    # an item's own --peak=GB: its full run's memory check (4 Dec: the core g200
        if "--peak" in own:                                # build passed 5 GB and the box's OOM killer took it; its smoke read 3.0)
            i = own.index("--peak")
            peak_own = float(own[i + 1])
            own = own[:i] + own[i + 2:]
        s = None
        try:
            if await_smoke:
                while subprocess.run(["pgrep", "-f", f"duet/scout/topo_run.py {p} --pass {pas} --smoke"], capture_output=True).returncode == 0:
                    time.sleep(20)
                s = summ(p, pas + "_smoke" + ("_" + tag if tag else ""))
                if not s or s.get("status") in ("refused", "early_fail", "mem_refused"):
                    log(f"{p}: awaited smoke {'wrote no summary' if not s else s.get('status')}; no full run")
                    return
                with lock:
                    peaks[p] = max(peaks.get(p, 0.0), float(s.get("peak_gb") or 0.0))
                log(f"{p}: awaited smoke, peak {s.get('peak_gb')} GB, gate {((s.get('gate') or {}).get('gate') or {}).get('ok')}, "
                    f"mass {s.get('mass_drawn_g')} -> {s.get('mass_topo_g')} g, worst {s.get('worst_drawn')} -> {s.get('worst_topo')}, "
                    f"accept_fail {s.get('accept_fail')}")
            elif not no_smoke:
                wait_mem(p, PEAK.get(p, 1.2), log)
                log(f"{p}: smoke")
                t0 = time.time()
                subprocess.run([sys.executable, os.path.join(HERE, "topo_run.py"), p, "--pass", pas, "--smoke"] + tagargs + extra + own, cwd=ROOT,
                               env=ENV, stdout=subprocess.DEVNULL, stderr=open(os.path.join(RUNS, f"_{p}_{pas}_smoke.err"), "w"))
                s = summ(p, pas + "_smoke" + ("_" + tag if tag else ""))
                if not s or s.get("status") in ("refused", "early_fail", "mem_refused"):
                    log(f"{p}: smoke {'wrote no summary' if not s else s.get('status')}: {str((s or {}).get('fail') or '')[:200]}; no full run")
                    return
                with lock:
                    peaks[p] = max(peaks.get(p, 0.0), float(s.get("peak_gb") or 0.0))
                log(f"{p}: smoke {round(time.time() - t0)} s, peak {s.get('peak_gb')} GB, gate {((s.get('gate') or {}).get('gate') or {}).get('ok')}, "
                    f"mass {s.get('mass_drawn_g')} -> {s.get('mass_topo_g')} g, worst {s.get('worst_drawn')} -> {s.get('worst_topo')}, "
                    f"accept_fail {s.get('accept_fail')}")
            if smoke_only:
                log(f"{p}: smoke only (no full run)")
                return
            af = (s or {}).get("accept_fail") or []
            unjoined = conn_unmet(p, pas + "_smoke" + ("_" + tag if tag else "")) or tiny_neck(s)
            if unjoined and any("gate FAIL" in x for x in af):
                log(f"{p}: smoke gate FAIL with drawn bodies still unjoined (connectivity row above its limit): the full run joins them")
            elif any("gate FAIL" in x for x in af) or ((s or {}).get("interface_bound") and any(x.startswith("weaker") for x in af)):
                # pass 6: a smoke the gate fails is a setup to fix (CLAUDE.md: a full run its check fails is stopped); an interface-bound
                # part's full run reads as its smoke (pass 5: B1 0.113 / 0.113, T0 0.064 / 0.064), so a weaker smoke stops it too
                log(f"{p}: smoke failed {af}; no full run (fix the setup)")
                return
            tl = TL.get(p, TL_DEFAULT)
            wait_mem(p, max(float((s or {}).get("peak_gb") or PEAK.get(p, 1.2)), peak_own or 0.0), log)
            log(f"{p}: full run, time limit {tl} s")
            t0 = time.time()
            subprocess.run([sys.executable, os.path.join(HERE, "topo_run.py"), p, "--pass", pas, "--time-limit", str(tl)] + tagargs + extra + own,
                           cwd=ROOT, env=ENV, stdout=subprocess.DEVNULL, stderr=open(os.path.join(RUNS, f"_{p}_{pas}.err"), "w"))
            s = summ(p, pas + ("_" + tag if tag else "")) or {}
            log(f"{p}: full {round(time.time() - t0)} s, accepted {s.get('accepted')}, mass {s.get('mass_drawn_g')} -> {s.get('mass_topo_g')} g, "
                f"worst {s.get('worst_drawn')} -> {s.get('worst_topo')}, mirror {(s.get('mirror') or {}).get('max_mm')}, "
                f"accept_fail {s.get('accept_fail')} {str(s.get('fail') or '')[:160]}")
            subprocess.run([sys.executable, os.path.join(HERE, "topo_index.py")], cwd=ROOT, capture_output=True)
        except Exception as ex:                                    # noqa: BLE001
            log(f"{p}: queue worker error {type(ex).__name__}: {ex}")
        finally:
            with lock:
                active.pop(p, None); peaks.pop(p, None)

    def outside():
        # this worktree's runs only (4 Dec, the coordinator: the rod-room node test is another worker's and not in these 2 slots)
        r = subprocess.run(["pgrep", "-f", os.path.join(HERE, "topo_run.py")], capture_output=True, text=True)
        return max(0, len(r.stdout.split()) - len(active))

    while queue or active:
        if queue and len(active) + outside() < a.slots:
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
