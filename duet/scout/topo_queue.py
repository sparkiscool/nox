"""Pass-N runs of the Duet Scout parts on a few slots, detached, longest first, every one ending by the deadline:

  nohup python3 duet/scout/topo_queue.py --pass pass1 --deadline 13:30 [parts...] > runs/duet_scout_topo/_queue_pass1.log 2>&1 &

Each slot takes the next part and runs its smoke (topo_run.py --smoke, ~3 iterations a stage; skipped when a smoke at the part's
current h and backend exists), writes its estimate (topo_estimate.py), then its full run with time_limit_s set at start: the time
left to the deadline less a 12 min margin (build, gate and export after the limit), shared over the waiting work by each part's mid
estimate (30 min for a part not smoked yet) when the work does not fit the slots, and never above 1.2 x the part's high estimate.

Slots (DEFAULT): the box has 4 cores shared with other workers, and one core stays free: slots = 4 - 1 - the load the other
workers put on it (1-min load average less this queue's own runs), between 2 and 3. A run starts only while the estimated peaks of
the running ones and its own, x 1.15, stay under 75 % of the RAM.
"""
import os, sys, json, time, argparse, subprocess, datetime, threading

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, HERE)
import topo_estimate as TE                                        # noqa: E402
from topo_run import H_DEFAULT, NODE_H, BACKEND                   # noqa: E402

ORDER = ["core", "head", "B3", "T0", "T2", "B7", "pod1", "pod2", "B0", "B2", "M1", "M3", "M7", "cradle", "B1"]
UNSMOKED_S = 1500       # a part not smoked yet counts 25 min (direct, h as set: head smoke mid 8 min, M7 15 min; 3 Dec)
MARGIN_S = 12 * 60
RUNS = os.path.join(ROOT, "runs", "duet_scout_topo")
ENV = dict(os.environ, OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1", MKL_NUM_THREADS="1")
lock = threading.Lock()


def log(s):
    with lock:
        print(time.strftime("%H:%M:%S", time.gmtime()), s, flush=True)


def ram_gb():
    for ln in open("/proc/meminfo"):
        if ln.startswith("MemTotal"):
            return int(ln.split()[1]) / 1e6
    return 15.0


def pgrep(pat):
    """python processes whose command line holds pat (a shell whose text only mentions it is not a run: 10:40 such a shell held a
    slot and the head's full run got 300 s)"""
    out = subprocess.run(["pgrep", "-af", pat], capture_output=True, text=True).stdout.splitlines()
    return [ln for ln in out if "pgrep" not in ln and len(ln.split()) > 1 and "python" in ln.split()[1]]


SMOKE = "pass1"          # the pass whose smokes give the estimates (main sets it to the pass run: each pass smokes its own setups)


def smoke_ok(p):
    sm = os.path.join(RUNS, p, SMOKE + "_smoke", "summary.json")
    if not os.path.exists(sm):
        return False
    s = json.load(open(sm))
    if s.get("status") == "refused" or not TE.estimate(os.path.dirname(sm)):     # a refused smoke has no rates: smoke again
        return False
    return s.get("h") == H_DEFAULT.get(p, NODE_H) and (s.get("backend") or "auto") != "mg"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("parts", nargs="*")
    ap.add_argument("--pass", dest="pas", default="pass1")
    ap.add_argument("--deadline", default="13:30", help="UTC hh:mm today")
    ap.add_argument("--max-slots", type=int, default=3)
    ap.add_argument("--min-slots", type=int, default=2)
    a = ap.parse_args()
    global SMOKE
    SMOKE = a.pas
    now = datetime.datetime.now(datetime.timezone.utc)
    hh, mm = map(int, a.deadline.split(":"))
    deadline = now.replace(hour=hh, minute=mm, second=0, microsecond=0).timestamp()
    queue = [p for p in ORDER if not a.parts or p in a.parts]
    active, peaks = {}, {}
    limit_gb = 0.75 * ram_gb()
    log(f"queue {queue}, deadline {a.deadline} UTC, slots {a.min_slots}-{a.max_slots}, memory budget {limit_gb:.1f} GB")

    def est_of(p):
        f = os.path.join(RUNS, p, SMOKE + "_smoke", "estimate.json")
        if os.path.exists(f) and smoke_ok(p):
            return json.load(open(f))
        f1 = os.path.join(RUNS, p, "pass1_smoke", "estimate.json")       # not smoked in this pass yet: pass 1's smoke for the share
        return json.load(open(f1)) if os.path.exists(f1) else None

    def worker(p):
        sd = os.path.join(RUNS, p, SMOKE + "_smoke")
        while pgrep(f"topo_run.py {p} --pass {SMOKE} --smoke"):      # a smoke an earlier queue started: wait for it
            time.sleep(20)
        if not smoke_ok(p):
            log(f"{p}: smoke (h {H_DEFAULT.get(p, NODE_H)}, backend direct)")
            subprocess.run([sys.executable, os.path.join(HERE, "topo_run.py"), p, "--pass", SMOKE, "--smoke"], cwd=ROOT, env=ENV,
                           stdout=subprocess.DEVNULL, stderr=open(os.path.join(RUNS, f"_{p}_smoke.err"), "w"))
        if not os.path.exists(os.path.join(sd, "summary.json")):
            log(f"{p}: smoke wrote no summary, no full run"); return
        e = TE.estimate(sd)
        s = json.load(open(os.path.join(sd, "summary.json")))
        log(f"{p}: smoke {s.get('total_s')} s, {e['s_per_it_light']} / {e['s_per_it_held']} s per it, peak {e['peak_gb']} GB, "
            f"est {e['wall_s']} s, smoke gate {e['smoke_gate']} accepted {e['smoke_accepted']} {str(s.get('fail') or '')[:120]}")
        with lock:
            peaks[p] = e["peak_gb"]
            left = deadline - time.time() - MARGIN_S
            waiting = e["wall_s"]["mid"] + sum((est_of(q) or {"wall_s": {"mid": UNSMOKED_S}})["wall_s"]["mid"] for q in queue)
            slots = max(a.min_slots, len(pgrep("duet/scout/topo_run.py")))   # the slots the queue keeps, not only those busy now
        if left < 300:
            log(f"{p}: no time left before the deadline, no full run"); return
        share = e["wall_s"]["high"] * 1.2 if waiting <= left * slots else e["wall_s"]["mid"] * (left * slots) / waiting
        tl = int(max(300, min(share, e["wall_s"]["high"] * 1.2, left)))
        log(f"{p}: full run, time limit {tl} s, ends by {time.strftime('%H:%M', time.gmtime(time.time() + tl + MARGIN_S))} UTC "
            f"(waiting work {waiting / 3600:.1f} h on {slots} slots, {left / 3600:.1f} h left)")
        r = subprocess.run([sys.executable, os.path.join(HERE, "topo_run.py"), p, "--pass", a.pas, "--time-limit", str(tl)], cwd=ROOT,
                           env=ENV, stdout=subprocess.DEVNULL, stderr=open(os.path.join(RUNS, f"_{p}_{a.pas}.err"), "w"))
        sm = os.path.join(RUNS, p, a.pas, "summary.json")
        s = json.load(open(sm)) if os.path.exists(sm) else {}
        log(f"{p}: ended rc {r.returncode}, accepted {s.get('accepted')}, mass {s.get('mass_drawn_g')} -> {s.get('mass_topo_g')} g, "
            f"worst {s.get('worst_drawn')} -> {s.get('worst_topo')}, {str(s.get('fail') or '')[:160]}")
        subprocess.run([sys.executable, os.path.join(HERE, "topo_index.py")], cwd=ROOT, capture_output=True)

    def run(p):
        try:
            worker(p)
        except Exception as ex:                                    # noqa: BLE001
            log(f"{p}: queue worker error {type(ex).__name__}: {ex}")
        finally:
            with lock:
                active.pop(p, None); peaks.pop(p, None)

    while queue or active:
        n = len(pgrep("duet/scout/topo_run.py"))      # every topo run on the box, this queue's or not, holds a slot
        load = os.getloadavg()[0]
        slots = max(a.min_slots, min(a.max_slots, int(4 - 1 - max(0.0, load - n) + 0.5)))
        if queue and n < slots:
            p = queue[0]
            e = est_of(p)
            if not (n and (sum(peaks.values()) + (e["peak_gb"] if e else 1.5)) * 1.15 > limit_gb):
                with lock:
                    queue.pop(0); active[p] = threading.Thread(target=run, args=(p,), daemon=True)
                log(f"{p}: slot {n + 1} of {slots} (load {load:.1f})")
                active[p].start()
                time.sleep(30)                  # let the load average see the new run before the next slot decision
                continue
        time.sleep(20)
    subprocess.run([sys.executable, os.path.join(HERE, "topo_index.py")], cwd=ROOT, capture_output=True)
    log("queue done")


if __name__ == "__main__":
    main()
