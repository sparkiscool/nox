"""Pass-N full runs of the Duet Scout parts on a few slots, each started once its smoke has an estimate, longest first, every one
ending by the deadline (its time_limit_s set at start), detached:

  nohup python3 duet/scout/topo_queue.py --pass pass1 --deadline 13:30 --slots 3 [parts...] > runs/duet_scout_topo/_queue_pass1.log &

A slot is any topo_run.py process on the box (smokes included), so the queue never runs more than --slots at once (one core left
free). A run starts only while the estimated peaks of the running ones and its own, x 1.15, stay under 75 % of the RAM. Its time
limit: the time left to the deadline less a 12 min margin (build, gate, export after the limit), shared over the waiting work by
each part's mid estimate (topo_estimate.py) when that work does not fit the slots, and never above the part's high estimate x 1.2.
"""
import os, sys, json, time, argparse, subprocess, datetime

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, HERE)
import topo_estimate as TE                                        # noqa: E402

ORDER = ["core", "head", "B3", "cradle", "B1", "T0", "T2", "B7", "pod1", "pod2", "B0", "B2", "M1", "M3", "M7"]
MARGIN_S = 12 * 60


def running():
    out = subprocess.run(["pgrep", "-af", "duet/scout/topo_run.py"], capture_output=True, text=True).stdout.splitlines()
    return [ln for ln in out if "pgrep" not in ln]


def ram_gb():
    for ln in open("/proc/meminfo"):
        if ln.startswith("MemTotal"):
            return int(ln.split()[1]) / 1e6
    return 15.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("parts", nargs="*")
    ap.add_argument("--pass", dest="pas", default="pass1")
    ap.add_argument("--deadline", default="13:30", help="UTC hh:mm today")
    ap.add_argument("--slots", type=int, default=3)
    a = ap.parse_args()
    now = datetime.datetime.now(datetime.timezone.utc)
    hh, mm = map(int, a.deadline.split(":"))
    deadline = now.replace(hour=hh, minute=mm, second=0, microsecond=0).timestamp()
    queue = [p for p in ORDER if not a.parts or p in a.parts]
    runs = os.path.join(ROOT, "runs", "duet_scout_topo")
    procs, peaks = {}, {}
    limit_gb = 0.75 * ram_gb()

    def log(s):
        print(time.strftime("%H:%M:%S", time.gmtime()), s, flush=True)

    log(f"queue {queue}, deadline {a.deadline} UTC, slots {a.slots}, memory budget {limit_gb:.1f} GB")
    while queue or procs:
        for p, pr in list(procs.items()):
            if pr.poll() is not None:
                log(f"{p} ended rc {pr.returncode}")
                del procs[p]; peaks.pop(p, None)
                subprocess.run([sys.executable, os.path.join(HERE, "topo_index.py")], cwd=ROOT, capture_output=True)
        ests = {}
        for p in queue:
            sd = os.path.join(runs, p, "pass1_smoke")
            if os.path.exists(os.path.join(sd, "summary.json")):
                ests[p] = json.load(open(os.path.join(sd, "estimate.json"))) if os.path.exists(os.path.join(sd, "estimate.json")) else TE.estimate(sd)
        ready = [p for p in queue if ests.get(p)]
        if ready and len(running()) < a.slots and (time.sleep(4) or len(running()) < a.slots):   # twice: a smoke lane starts its next at once
            p = ready[0]; e = ests[p]
            if (sum(peaks.values()) + e["peak_gb"]) * 1.15 > limit_gb and procs:
                time.sleep(20); continue
            left = deadline - time.time() - MARGIN_S
            if left < 300:
                log(f"{p}: no time left before the deadline, not started"); queue.remove(p); continue
            waiting = sum(ests[q]["wall_s"]["mid"] if q in ests else 1800 for q in queue)   # a part still smoking counts 30 min (E)
            free = a.slots - len(running())
            share = e["wall_s"]["mid"] * min(1.0, (left * a.slots) / max(waiting, 1.0)) if waiting > left * a.slots else e["wall_s"]["high"] * 1.2
            tl = int(max(300, min(share, e["wall_s"]["high"] * 1.2, left)))
            env = dict(os.environ, OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1", MKL_NUM_THREADS="1")
            cmd = [sys.executable, os.path.join(HERE, "topo_run.py"), p, "--pass", a.pas, "--time-limit", str(tl)]
            procs[p] = subprocess.Popen(cmd, cwd=ROOT, env=env, stdout=subprocess.DEVNULL, stderr=open(os.path.join(runs, f"_{p}_{a.pas}.err"), "w"))
            peaks[p] = e["peak_gb"]; queue.remove(p)
            log(f"{p}: started, time limit {tl} s (est {e['wall_s']}, peak {e['peak_gb']} GB), ends by "
                f"{time.strftime('%H:%M', time.gmtime(time.time() + tl + MARGIN_S))} UTC; {free} slot(s) were free")
            continue
        time.sleep(20)
    subprocess.run([sys.executable, os.path.join(HERE, "topo_index.py")], cwd=ROOT, capture_output=True)
    log("queue done")


if __name__ == "__main__":
    main()
