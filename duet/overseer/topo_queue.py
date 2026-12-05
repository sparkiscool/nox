"""The Overseer's topology runs, core first (the landing limit's B1-CS+ socket), on at most 2 slots under the Overseer's own lock:

  flock /tmp/claude-0/heavy_os.lock python3 duet/overseer/topo_queue.py --pass pass1 [--slots 2] [--busy pid]... [part[@scale[@prep]]...] \
      > duet/overseer/topo_runs/_queue_pass1.log 2>&1

Each slot takes the next part and runs its smoke (topo_run.py --smoke, 2 iterations a stage: s per iteration and peak memory; kept
when a smoke of the same setup exists), then its full run with a time limit from the smoke (1.3 x the smoke's time scaled to the
capped iterations, 20 min to --max-s). A part starts only while the free memory is over its peak x 1.15 + 1 GB (the smoke's peak,
or PEAK_E before its smoke), the controller's rule (4 Dec); else it waits for one of this queue's own jobs to end.
"""
import os, re, sys, json, time, argparse, subprocess, glob, shutil, fcntl

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, HERE)
ORDER = ["core", "head", "carrier", "B1", "B3", "B2", "B0", "B7", "T1", "T2", "T3", "T0", "pod1", "pod2", "RC", "RB", "CML", "CMB",
         "NA", "rearstop", "coreA", "coreB", "plate1"]
PEAK_E = dict(core=6.0, head=6.0, carrier=6.0)       # GB before a smoke (E: the core's smoke 6.03 with its gate; the carrier's 5.0
# in its gate when the box killed it, the finish's 0.25 mm gate sets the peak); any other part 3.0 (E) until its smoke measures it
PEAK_E_PASS = dict(pass2=dict(core=8.5, coreA=7.0, coreB=6.0), pass5=dict(core=8.5, coreA=7.0, coreB=6.0))   # E: pass2's core (room grown 8) was killed at 5.7 GB in its first fine solves next to the
# head's smoke; its build reads 8.3 GB from the envelope: it runs with no other job of this worker. Its pieces at h 2.0 (topo_piece.py):
# 43,685 and 35,232 room cells against the whole core's 40,151 at 2.5, half its envelope each (E)
ENV = dict(os.environ, OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1", MKL_NUM_THREADS="1")
RUNS = os.path.join(HERE, "topo_runs")


def log(s):
    print(time.strftime("%H:%M:%S", time.gmtime()), s, flush=True)


DISK_MIN_GB = 3.0        # the controller (4 Dec, after the box's disk filled at 19:56Z): a job starts only with 3 GB free on disk


def disk_gb():
    return shutil.disk_usage(RUNS).free / 1e9


def other_jobs():
    """the Overseer's topology jobs on the box run from another worktree (the node-room worker's): [(pid, args)]; the Scout's are not"""
    hit, par = {}, {}
    for d in os.listdir("/proc"):
        if not d.isdigit():
            continue
        try:
            argv = [x.decode(errors="ignore") for x in open(f"/proc/{d}/cmdline", "rb").read().split(b"\0") if x]
            cwd = os.readlink(f"/proc/{d}/cwd")
            par[int(d)] = int(open(f"/proc/{d}/stat").read().rsplit(")", 1)[1].split()[1])
        except (OSError, ValueError, IndexError):
            continue
        if not argv or not os.path.basename(argv[0]).startswith("python"):
            continue
        s = " ".join(argv)
        if ROOT in s or cwd.startswith(ROOT) or "duet/scout/" in s or "duet.scout" in s or "topo_queue" in s:
            continue
        # an Overseer job: its topo_run, or a node-room driver for the Overseer (the Scout's drivers are not ours)
        if ("topo_run" in s and "overseer" in s) or ("node_room" in s and " overseer " in s + " "):
            hit[int(d)] = s

    above = set()
    for p in hit:
        q = par.get(p)
        while q and q > 1:
            above.add(q)
            q = par.get(q)
    # a job is a topo_run; a driver counts as one only until it has started one (a driver running 2 counts 2)
    return [(p, s) for p, s in hit.items() if p not in above]


def clean(d, keep_density=False):
    """a finished run's folder down to what is kept: no checkpoints or view meshes (the controller, 4 Dec: disk)"""
    for pat in ("*ck*.npz", "*_view.stl", "*.prev") + (() if keep_density else ("*.npz",)):
        for f in glob.glob(os.path.join(d, pat)):
            try:
                os.remove(f)
            except OSError:
                pass


CG = "/sys/fs/cgroup/memory/process_api"   # the box's jobs share one memory cgroup (claude-code-bash, 14.3 GB): its limit, not the box's
#                                            16.4 GB, is what kills (coreA's smoke, 4.9 GB, at 20:19Z with others' jobs at 9 GB)


def cg_free_gb():
    import glob as _g
    for d in _g.glob(os.path.join(CG, "*", "claude-code-bash")):
        try:
            lim = int(open(os.path.join(d, "memory.limit_in_bytes")).read())
            use = int(open(os.path.join(d, "memory.usage_in_bytes")).read())
            st = dict(ln.split() for ln in open(os.path.join(d, "memory.stat")))
            return (lim - use + int(st.get("total_inactive_file", 0))) / 1e9
        except (OSError, ValueError):
            pass
    return None


def avail_gb():
    m = 8.0
    for ln in open("/proc/meminfo"):
        if ln.startswith("MemAvailable"):
            m = int(ln.split()[1]) / 1e6
    c = cg_free_gb()
    return min(m, c) if c is not None else m


def setup_hash(p, pas):
    from topo_run import setup_hash as sh
    return sh(os.path.join(HERE, "topo", pas, p))


def smoke_of(p, pas, free=False):
    f = os.path.join(RUNS, p, pas + "_smoke" + ("_free" if free else ""), "summary.json")
    if not os.path.exists(f):
        return None
    s = json.load(open(f))
    return s if s.get("setup_hash") == setup_hash(p, pas) and s.get("status") != "refused" else None


def peak_of(p, pas, free=False):
    s = smoke_of(p, pas, free)
    return float(s.get("peak_rss_gb") or s.get("peak_gb") or 3.0) if s else PEAK_E_PASS.get(pas, {}).get(p) or PEAK_E.get(p, 3.0)


def smoke_bodies(p, pas, free=False):
    """the smoke build's body count: the gate's plain bodies, else the engine's own count (result.json)"""
    import re
    d = os.path.join(RUNS, p, pas + "_smoke" + ("_free" if free else ""))
    s = json.load(open(os.path.join(d, "summary.json")))
    m = re.search(r"'bodies_plain': (\d+)", ((s.get("gate") or {}).get("gate") or {}).get("line") or "")
    if m:
        return int(m.group(1))
    f = os.path.join(d, "result.json")
    if not os.path.exists(f):
        return None
    r = json.load(open(f))
    sol = r.get("solid") if isinstance(r.get("solid"), dict) else {}
    return sol.get("bodies_plain") or (r.get("bodies") or {}).get("bodies") if isinstance(r.get("bodies"), dict) else sol.get("bodies_plain")


def rss_gb(pid):
    """the memory of a process and its children, GB"""
    tot, kids = 0, {pid}
    for _ in range(3):
        for d in os.listdir("/proc"):
            if d.isdigit():
                try:
                    st = open(f"/proc/{d}/stat").read().rsplit(")", 1)[1].split()
                    if int(st[1]) in kids:
                        kids.add(int(d))
                except (OSError, IndexError, ValueError):
                    pass
    for k in kids:
        try:
            tot += int(next(ln for ln in open(f"/proc/{k}/status") if ln.startswith("VmRSS")).split()[1])
        except (OSError, StopIteration):
            pass
    return tot / 1e6


def time_limit(p, pas, max_s, free=False):
    s = smoke_of(p, pas, free)
    if not s or not s.get("total_s"):
        return max_s
    from topo_run import PASS_CAPS, PART_CAPS
    caps = dict(PASS_CAPS, **PART_CAPS.get(p, {}))
    k = (6 * caps["max_stage"] + caps["hold_stage"]) / (6 * 2 + 2)
    return int(min(max_s, max(1200, 1.3 * k * float(s["total_s"]))))


def spec(p, tag, gs, pas):
    """a queue entry: part[@gen_scale[@opts]], opts '+'-joined: prep (its setup again), passN (that pass's setup, not the queue's),
    free (no room floor: the generated volume is the drawn part's free material x the scale; its own smoke, <pass>_smoke_free, and
    tag ..._free). A gen_scale other than the queue's gets its own tag g<100 x scale> (1.0: untagged)"""
    bits = p.split("@"); part = bits[0]
    g = float(bits[1]) if len(bits) > 1 and bits[1] else gs
    opts = [o for b in bits[2:] for o in b.split("+") if o]
    t = tag if g == gs else ("" if g == 1.0 else f"g{int(round(g * 100))}")
    free = "free" in opts
    if free:
        t = (t + "_" if t else "") + "free"
    return part, g, t, "prep" in opts, next((o for o in opts if o.startswith("pass")), pas), free


def one(p, pas, max_s, tag="", gs=1.0, build=""):
    """a slot's work on one entry: its setup again if asked (topo_prep --only), smoke (unless one of this setup exists), the full run"""
    rerun = "rerun" in p.split("@", 2)[-1].split("+") if p.count("@") >= 2 else False
    p, gs, tag, prep, pas, free = spec(p, tag, gs, pas)
    if prep:
        log(f"{p}: prep"); rc = subprocess.run(NICE + [sys.executable, os.path.join(HERE, "topo_prep.py"), "--pass", pas, "--only", p]
                                               + (["--build", build] if build else []), cwd=ROOT, env=ENV, stdout=subprocess.DEVNULL,
                                               stderr=subprocess.DEVNULL).returncode
        log(f"{p}: prep rc {rc}")
    fl = ["--room-floor", "0"] if free else []
    run = lambda extra: subprocess.run(NICE + [sys.executable, os.path.join(HERE, "topo_run.py"), p, "--pass", pas] + fl + extra,
                                       cwd=ROOT, env=ENV, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode
    def killed_wait(what, k):           # killed by the box's memory cgroup (other sessions' jobs grew): not a strike; wait, then again
        log(f"{p} {pas}: {what} killed by the box's memory (try {k}); again once {peak_of(p, pas, free) * 1.15 + 1.0:.1f} GB is free")
        time.sleep(120)
        while avail_gb() < peak_of(p, pas, free) * 1.15 + 1.0 or disk_gb() < DISK_MIN_GB:
            time.sleep(30)
    if smoke_of(p, pas, free) is None:
        for k in range(1, 4):
            log(f"{p} {pas}: smoke{' (free)' if free else ''}"); rc = run(["--smoke"] + (["--tag", "free"] if free else [])); log(f"{p}: smoke rc {rc}")
            if rc != -9 or k == 3:
                break
            killed_wait("smoke", k)
    s = smoke_of(p, pas, free)
    if s is None:
        log(f"{p}: no smoke, no full run"); return 1
    nb = smoke_bodies(p, pas, free)
    if nb is not None and nb > 1:             # the controller (4 Dec): a full run its smoke fails is dropped; a smoke fails when the
        log(f"{p}: smoke built {nb} bodies, no full run"); return 1      # setup splits the part (pass1: pod 1 and the carrier's 2nd)
    clean(os.path.join(RUNS, p, pas + "_smoke" + ("_free" if free else "")))
    while avail_gb() < peak_of(p, pas, free) * 1.15 + 1.0 or disk_gb() < DISK_MIN_GB:
        time.sleep(30)
    tl = time_limit(p, pas, max_s, free)
    d = os.path.join(RUNS, p, pas + (("_" + tag) if tag else ""))
    if rerun:                                  # an entry '...+rerun': the full run ran already (in a job started before this rule)
        hu = hurried(d, tl)
        if not hu:
            log(f"{p} {pas}: {os.path.basename(d)} ended inside 75 % of its limit; no rerun"); return 0
    else:
        log(f"{p} {pas}: full run, time limit {tl} s (smoke {s.get('total_s')} s, peak {peak_of(p, pas, free)} GB)")
        ex = (["--tag", tag] if tag else []) + (["--gen-scale", str(gs)] if gs != 1.0 else [])
        for k in range(1, 4):
            rc = run(["--time-limit", str(tl)] + ex); log(f"{p} {pas}: full rc {rc} {' '.join(ex)}")
            if rc != -9 or k == 3:
                break
            killed_wait("full run", k)
        clean(d, keep_density=p.startswith("core"))
        hu = hurried(d, tl)
    if hu:                                     # the controller (4 Dec): a run that hurried or hit its wall-clock limit is rerun before it
        log(f"{p} {pas}: {hu}; not accepted, rerun with twice the time")   # is accepted, and its summary says so
        tag2 = (tag or "full") + "r"
        while avail_gb() < peak_of(p, pas, free) * 1.15 + 1.0 or disk_gb() < DISK_MIN_GB:
            time.sleep(30)
        ex2 = ["--tag", tag2] + (["--gen-scale", str(gs)] if gs != 1.0 else [])
        note = f"rerun of {os.path.basename(d)}: {hu}"
        rc = run(["--time-limit", str(2 * tl), "--note", note] + ex2); log(f"{p} {pas}: rerun rc {rc} {' '.join(ex2)}")
        d2 = os.path.join(RUNS, p, pas + "_" + tag2)
        clean(d2, keep_density=p.startswith("core"))
        hu2 = hurried(d2, 2 * tl)
        if hu2:
            log(f"{p} {pas}: the rerun too: {hu2}")
    return 0 if rerun and not hu else rc


NICE_AT = 10       # the controller (4 Dec): topology runs at nice 10 (the launcher's nice and an inner nice 15 put RC's at 19)
NICE = ["nice", "-n", str(max(0, NICE_AT - os.nice(0)))]


def hurried(d, tl):
    """a full run's wall-clock trouble from its log: '' when its fine layout ended inside 75 % of the limit, else what happened; a
    hurried run's summary is marked (hurried, not accepted) here too, for runs started before topo_run.py wrote it"""
    lp, sp = os.path.join(d, "log.txt"), os.path.join(d, "summary.json")
    if not os.path.exists(lp):
        return ""
    st = re.findall(r"layout: stopped \((\w+)\) at it (\d+), beta (\d+), (\d+) s", open(lp).read())
    if not st:
        return ""
    why, it, beta, ts = st[-1]; ts = int(ts)
    if why != "time" and ts <= 0.75 * tl:
        return ""
    msg = (f"hit its {tl:.0f} s limit at it {it}, beta {beta}" if why == "time" else
           f"hurried: its layout ran {ts} s, past 75 % of its {tl:.0f} s limit, so its last stages were cut to 3 iterations")
    if os.path.exists(sp):
        sm = json.load(open(sp)); sm.update(layout_stop=why, layout_s=ts, hurried=True, accepted=False,
                                            note=(sm.get("note", "") + "; " if sm.get("note") else "") + msg)
        json.dump(sm, open(sp, "w"), indent=1, default=str)
    return msg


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
    ap.add_argument("--reserve-for", default="", help="keep one slot free until a job of another worktree with this part name starts "
                    "(the controller, 4 Dec: the node-room worker's B1 test)")
    ap.add_argument("--lock", default="", help="the box's lock: taken while this queue's jobs fill every slot, so a job waiting on it starts "
                    "when one of ours ends; jobs of other worktrees take slots (other_jobs)")
    a = ap.parse_args()
    if a.one:
        sys.exit(one(a.one, a.pas, a.max_s, a.tag, a.gen_scale, a.build))
    queue = [p for p in a.parts if p.split("@")[0] in ORDER] if a.parts else list(ORDER)      # the order given, else ORDER
    active = {}
    log(f"queue {queue} pass {a.pas}, slots {a.slots}")
    pk = lambda p: (lambda q: peak_of(q[0], q[4], q[5]))(spec(p, a.tag, a.gen_scale, a.pas))
    waited = set()

    def ready(p):                          # a '+rerun' entry waits for its run (in a job started before this rule) to write its summary
        if p.count("@") < 2 or "rerun" not in p.split("@", 2)[-1].split("+"):
            return True
        q = spec(p, a.tag, a.gen_scale, a.pas)
        return os.path.exists(os.path.join(RUNS, q[0], q[4] + (("_" + q[2]) if q[2] else ""), "summary.json"))
    seen = not a.reserve_for; held = None; said = set()
    while queue or active:
        for p, (pr, t0) in list(active.items()):
            if pr.poll() is not None:
                log(f"end {p} rc {pr.returncode} {time.time() - t0:.0f} s"); del active[p]
        busy = sum(1 for pid in a.busy if os.path.exists(f"/proc/{pid}"))
        oth = other_jobs() if (a.lock or a.reserve_for) else []
        if not seen and any(a.reserve_for in s_.split() for _, s_ in oth):
            seen = True; log(f"{a.reserve_for} started from another worktree: its kept slot is free to use when it ends")
        if len(oth) != len(said):
            log(f"other worktrees' Overseer jobs: {len(oth)}"); said = set(x for x, _ in oth)
        busy += len(oth); keep = 0 if seen else 1          # jobs running elsewhere; the slot kept for the awaited job
        if held is not None and len(active) + busy < a.slots:
            fcntl.flock(held, fcntl.LOCK_UN); held.close(); held = None
        while queue and len(active) + busy + keep < a.slots:
            if disk_gb() < DISK_MIN_GB:
                if "disk" not in waited:
                    log(f"waits: {disk_gb():.1f} GB free on disk, needs {DISK_MIN_GB}"); waited.add("disk")
                break
            waited.discard("disk")
            if a.lock and len(active) + busy + 1 >= a.slots and held is None:    # this start fills the box: take the lock
                fd = open(a.lock, "a+")
                try:
                    fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB); held = fd
                except BlockingIOError:
                    fd.close()
                    if "lock" not in waited:
                        log("the box's lock is held elsewhere: no start that fills the box"); waited.add("lock")
                    break
                waited.discard("lock")
            # the first entry that fits (round 2): the free memory less what each running job may still take (its peak less its
            # present memory), over the entry's peak x 1.15 + 1 GB; two core pieces never grow at once on the box
            room = avail_gb() - sum(max(0.0, pk(q) - rss_gb(pr.pid)) for q, (pr, _) in active.items())
            fit = [p for p in queue if room >= pk(p) * 1.15 + 1.0 and ready(p)]
            if not fit:
                if all(not ready(q) for q in queue):
                    break
                if queue[0] not in waited:
                    log(f"{queue[0]} waits: {room:.1f} GB to spare, needs {pk(queue[0]) * 1.15 + 1.0:.1f}"); waited.add(queue[0])
                break
            p = fit[0]; need = pk(p) * 1.15 + 1.0
            queue.remove(p)
            log(f"start {p} ({room:.1f} GB to spare, needs {need:.1f})")
            active[p] = (subprocess.Popen([sys.executable, os.path.abspath(__file__), "--pass", a.pas, "--max-s", str(a.max_s), "--one", p, "--tag", a.tag, "--gen-scale", str(a.gen_scale), "--build", a.build],
                                          cwd=ROOT, env=ENV), time.time())
        time.sleep(15)
    log("queue done")


if __name__ == "__main__":
    main()
