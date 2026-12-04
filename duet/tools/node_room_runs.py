"""Rod-room node runs (duet/lib/node_room.py): one node's smoke, then its full runs at each generated-volume scale, on at most
SLOTS at once, under the lock the caller takes (the Scout's /tmp/claude-0/heavy.lock, the Overseer's heavy_os.lock):

  flock /tmp/claude-0/heavy.lock python3 duet/tools/node_room_runs.py scout B1 --pass rodroom --h 1.25 > runs/duet_scout_topo/_rodroom_B1.log 2>&1
  flock /tmp/claude-0/heavy_os.lock python3 duet/tools/node_room_runs.py overseer B1 --pass rodroom --h 1.5 > duet/overseer/topo_runs/_rodroom_B1.log 2>&1

A start waits until MemAvailable is over the smoke's peak x 1.15 + 1 GB and the disk has 3 GB free (the coordinator, 4 Dec). Each
full run is tagged g<100 x scale> (g100 equal mass, g80, g60). After a run its checkpoints (ck*.npz) are removed (density.npz stays
for a rebuild). The setup: topo_prep --pass <pass> --rod-room --only <part> first.
"""
import os, sys, json, time, argparse, subprocess, glob, threading

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
ENV = dict(os.environ, OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1", MKL_NUM_THREADS="1")
RUNNER = dict(scout="duet/scout/topo_run.py", overseer="duet/overseer/topo_run.py")
RUNS = dict(scout="runs/duet_scout_topo", overseer="duet/overseer/topo_runs")
DISK_MIN_GB = 3.0


def log(s):
    print(time.strftime("%H:%M:%S", time.gmtime()), s, flush=True)


def mem_gb():
    """free memory, GB: the box's MemAvailable, or less where this process's memory cgroup is tighter (the shell jobs of every
    session on the box share one cgroup, 14.3 GB on 4 Dec; its OOM killer took coreA's and this B1 smoke at once while MemAvailable
    read 10 GB): the cgroup's limit less its usage, its inactive file cache counted free"""
    av = 0.0
    for ln in open("/proc/meminfo"):
        if ln.startswith("MemAvailable"):
            av = int(ln.split()[1]) / 1e6
    try:
        cg = next(ln.split(":", 2)[2].strip() for ln in open("/proc/self/cgroup") if ln.split(":", 2)[1] == "memory")
        d = "/sys/fs/cgroup/memory" + cg
        lim = int(open(d + "/memory.limit_in_bytes").read()); use = int(open(d + "/memory.usage_in_bytes").read())
        ina = next((int(ln.split()[1]) for ln in open(d + "/memory.stat") if ln.startswith("total_inactive_file ")), 0)
        if lim < 1 << 50:
            av = min(av, (lim - use + ina) / 1e9)
    except (OSError, StopIteration, IndexError, ValueError):
        pass
    return av


def disk_gb():
    st = os.statvfs("/")
    return st.f_bavail * st.f_frsize / 1e9


def wait_room(what, peak):
    said = False
    while mem_gb() <= peak * 1.15 + 1.0 or disk_gb() < DISK_MIN_GB:
        if not said:
            log(f"{what}: waiting ({mem_gb():.1f} GB memory free, needs {peak * 1.15 + 1.0:.1f}; {disk_gb():.1f} GB disk, needs {DISK_MIN_GB})")
            said = True
        time.sleep(30)


def other_jobs(drone):
    """the same drone's topology jobs on the box run from other worktrees (the coordinator's queues): each takes one of the lock's
    2 slots (the coordinator, 4 Dec: at most 2 jobs per lock)"""
    n = 0
    for d in os.listdir("/proc"):
        if not d.isdigit():
            continue
        try:
            argv = [x.decode(errors="ignore") for x in open(f"/proc/{d}/cmdline", "rb").read().split(b"\0") if x]
            cwd = os.readlink(f"/proc/{d}/cwd")
        except OSError:
            continue
        if not argv or not os.path.basename(argv[0]).startswith("python"):
            continue
        s = " ".join(argv)
        if cwd.startswith(ROOT) or ROOT in s:
            continue
        if f"{drone}/topo_run.py" in s or f"duet.{drone}.topo_run" in s:
            n += 1
    return n


def summ(drone, part, folder):
    f = os.path.join(ROOT, RUNS[drone], part, folder, "summary.json")
    return json.load(open(f)) if os.path.exists(f) else None


def run(drone, part, pas, extra, folder):
    t0 = time.time()
    cmd = ["nice", "-n", "10", sys.executable, os.path.join(ROOT, RUNNER[drone]), part, "--pass", pas] + extra
    log(f"start {folder}: {' '.join(cmd[3:])}")
    err = open(os.path.join(ROOT, RUNS[drone], f"_{part}_{folder}.err"), "w")
    rc = subprocess.run(cmd, cwd=ROOT, env=ENV, stdout=subprocess.DEVNULL, stderr=err).returncode
    for f in glob.glob(os.path.join(ROOT, RUNS[drone], part, folder, "*ck*.npz")):
        os.remove(f)
    s = summ(drone, part, folder) or {}
    log(f"end {folder}: rc {rc}, {round(time.time() - t0)} s, peak {s.get('peak_gb')} GB, mass {s.get('mass_drawn_g')} -> "
        f"{s.get('mass_topo_g')} g, worst {s.get('worst_drawn')} -> {s.get('worst_topo')}, gate "
        f"{((s.get('gate') or {}).get('gate') or {}).get('ok')}, wall2 {((s.get('gate') or {}).get('wall2') or {}).get('ok')}, "
        f"accepted {s.get('accepted')} {s.get('accept_fail') or ''} {str(s.get('fail') or '')[:200]}")
    return s


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("drone", choices=sorted(RUNNER))
    ap.add_argument("part")
    ap.add_argument("--pass", dest="pas", default="rodroom")
    ap.add_argument("--h", type=float, required=True)
    ap.add_argument("--scales", default="1.0,0.8,0.6")
    ap.add_argument("--slots", type=int, default=2, help="this lock's slots, the same drone's jobs from other worktrees counted")
    ap.add_argument("--tl", type=float, default=0.0, help="full run time limit, s (default: from the smoke, 20 min to --max-s)")
    ap.add_argument("--max-s", type=float, default=3 * 3600)
    ap.add_argument("--no-smoke", action="store_true")
    ap.add_argument("--peak", type=float, default=3.0, help="GB before the smoke reads it (E)")
    a = ap.parse_args()
    hx = ["--h", str(a.h)]
    peak = a.peak
    s = summ(a.drone, a.part, a.pas + "_smoke") if a.no_smoke else None
    if not a.no_smoke:
        wait_room("smoke", peak)
        s = run(a.drone, a.part, a.pas, ["--smoke"] + hx, a.pas + "_smoke")
    if not s or s.get("status") in ("refused", "early_fail", "mem_refused") or s.get("mass_topo_g") is None:
        log("smoke gave no part: no full run (fix the setup)")
        return
    peak = max(float(s.get("peak_rss_gb") or 0.0), float(s.get("peak_gb") or 0.0), 0.5)
    tl = a.tl or int(min(a.max_s, max(1200, 8.0 * float(s.get("total_s") or 600))))
    log(f"smoke: {s.get('total_s')} s, peak {peak} GB; full runs at {a.scales}, time limit {tl} s, {a.slots} slots")
    todo = [float(x) for x in a.scales.split(",") if x]
    active = []
    said_oth = -1
    while todo or active:
        active = [t for t in active if t.is_alive()]
        oth = other_jobs(a.drone)
        if oth != said_oth:
            log(f"other worktrees' {a.drone} jobs: {oth}"); said_oth = oth
        if todo and len(active) + oth < a.slots:
            g = todo[0]
            wait_room(f"g{int(round(g * 100))}", peak)
            todo.pop(0)
            tag = f"g{int(round(g * 100))}"
            t = threading.Thread(target=run, args=(a.drone, a.part, a.pas, hx + ["--tag", tag, "--gen-scale", str(g), "--time-limit", str(tl)],
                                                   a.pas + "_" + tag), daemon=True)
            t.start(); active.append(t)
            time.sleep(300)                    # its layout's peak shows (after its first iterations) before the next start is judged
            continue
        time.sleep(20)
    log("done")


if __name__ == "__main__":
    main()
