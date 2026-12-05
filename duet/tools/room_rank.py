"""Run one node's room variants (duet/tools/room_variants.py setups, passes rr_<variant>) one topology run each, at most --slots of
this drone's jobs on the box at once (this worktree's other runs and, for the Overseer, the other worktrees' counted), each start
waiting for memory (the cgroup's, duet/tools/node_room_runs.mem_gb) over --peak x 1.15 + 1 GB and 3 GB of disk. Then one table.
    python3 duet/tools/room_rank.py scout B1 --h 1.5 --tag rk --tl 1500 --peak 1.6          # the ranking runs, equal mass
    python3 duet/tools/room_rank.py scout B1 --variants hull,base --h 1.25 --tag full --tl 5400  # the top two, full grid
    python3 duet/tools/room_rank.py scout B1 --variants hull --h 1.25 --tag g80 --gen-scale 0.8   # a lighter scale of the pick
Fairness (the coordinator, 4 Dec: the box at load 17, wall-clock limits cut some runs short): --budget gives every run the same
iteration budget (the engine's stage caps, min / max / hold iterations a stage) and --tl is then set far past it (10 h, so the 75 %
hurry never starts and no run stops on time); each row records the run's iterations, the beta stage reached and why it stopped.
It takes no lock itself: it runs inside the slots of the lock this worktree's rod-room chain (node_room_runs.py, under flock)
holds, so it never runs more than that lock's 2 jobs. Folders: <runs>/<part>/rr_<variant>_<tag>/ (summary.json)."""
import os, sys, re, json, time, argparse, subprocess, glob, threading

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, "duet", "tools"))
import node_room_runs as NRR                                    # noqa: E402

ENV = dict(os.environ, OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1", MKL_NUM_THREADS="1")


def mine(drone):
    """this worktree's running topology jobs of the drone (the chain's runs and this tool's)"""
    n = 0
    for d in os.listdir("/proc"):
        if not d.isdigit():
            continue
        try:
            argv = [x.decode(errors="ignore") for x in open(f"/proc/{d}/cmdline", "rb").read().split(b"\0") if x]
        except OSError:
            continue
        if argv and os.path.basename(argv[0]).startswith("python") and any(x == os.path.join(ROOT, NRR.RUNNER[drone]) for x in argv):
            n += 1
    return n


def stopped(drone, part, folder, tl):
    """the main layout's end from its log: why it stopped, its last iteration and beta stage, its seconds, hurried or not"""
    f = os.path.join(ROOT, NRR.RUNS[drone], part, folder, "log.txt")
    if not os.path.exists(f):
        return {}
    m = None
    for ln in open(f, errors="ignore"):
        q = re.search(r"layout: stopped \((\w+)\) at it (\d+), beta (\d+), (\d+) s", ln)
        if q:
            m = q
    if not m:
        return {}
    sec = int(m.group(4))
    return dict(stop=m.group(1), its=int(m.group(2)), beta=int(m.group(3)), layout_s=sec, hurried=bool(tl and sec > 0.75 * tl))


def row(drone, part, folder, tl=0.0):
    s = NRR.summ(drone, part, folder) or {}
    g = s.get("gate") or {}
    return dict(**stopped(drone, part, folder, tl), **dict(folder=folder, mass_g=s.get("mass_topo_g"), drawn_g=s.get("mass_drawn_g"), worst=s.get("worst_topo"),
                worst_drawn=s.get("worst_drawn"), gate=(g.get("gate") or {}).get("ok"), wall2=(g.get("wall2") or {}).get("ok"),
                accepted=s.get("accepted"), s=s.get("total_s"), peak_gb=s.get("peak_gb"), h=s.get("h"), gen_cm3=s.get("gen_cm3"),
                fail=s.get("accept_fail") or s.get("fail")))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("drone", choices=sorted(NRR.RUNNER))
    ap.add_argument("part")
    ap.add_argument("--variants", default="base,e3,e10,nowebs,hull,hull10,lin25,hub45")
    ap.add_argument("--h", type=float, required=True)
    ap.add_argument("--tag", default="rk")
    ap.add_argument("--gen-scale", type=float, default=1.0)
    ap.add_argument("--tl", type=float, required=True)
    ap.add_argument("--slots", type=int, default=2)
    ap.add_argument("--peak", type=float, default=3.0)
    ap.add_argument("--budget", default="", help="min,max,hold iterations a stage for every run (e.g. 3,5,6); --tl then 36000")
    ap.add_argument("--equal-mass", action="store_true", help="pass --gen = gen-scale x (the drawn node less the variant's fixed "
                    "bodies), C: the Overseer's default gen is at least 10 %% of the room, over equal mass once the room is large")
    a = ap.parse_args()
    todo = [v for v in a.variants.split(",") if v]
    caps = []
    if a.budget:
        mn, mx, hd = (int(x) for x in a.budget.split(","))
        caps = ["--set", f"min_stage={mn}", "--set", f"max_stage={mx}", "--set", f"hold_stage={hd}"]
        a.tl = max(a.tl, 36000.0)
    threads = []
    NRR.log(f"{a.drone} {a.part}: {todo} at h {a.h}, gen x {a.gen_scale}, {a.tl:.0f} s each, {a.slots} slots")
    while todo:
        used = mine(a.drone) + (NRR.other_jobs(a.drone) if a.drone == "overseer" else 0)
        if used < a.slots:
            v = todo[0]
            sj = os.path.join(ROOT, "duet", a.drone, "topo", f"rr_{v}", a.part, "setup.json")
            while not os.path.exists(sj) or time.time() - os.path.getmtime(sj) < 60:   # its setup still being written
                time.sleep(20)
            NRR.wait_room(f"rr_{v}", a.peak)
            if mine(a.drone) + (NRR.other_jobs(a.drone) if a.drone == "overseer" else 0) >= a.slots:
                continue
            todo.pop(0)
            extra = ["--h", str(a.h), "--tag", a.tag, "--gen-scale", str(a.gen_scale), "--time-limit", str(int(a.tl))] + caps
            if a.equal_mass:
                js = json.load(open(os.path.join(ROOT, "duet", a.drone, "topo", f"rr_{v}", a.part, "setup.json")))
                g = round(a.gen_scale * (js["orig_mm3"] - js["rod_room"]["fixed_mm3"]) / 1000.0, 2)
                extra += ["--gen", str(g)]
                NRR.log(f"rr_{v}: equal mass x {a.gen_scale}: gen {g} cm3 (drawn {js['orig_mm3']:.0f} less fixed {js['rod_room']['fixed_mm3']:.0f} mm3, C)")
            t = threading.Thread(target=NRR.run, args=(a.drone, a.part, f"rr_{v}", extra, f"rr_{v}_{a.tag}"), daemon=True)
            t.start(); threads.append(t)
            time.sleep(240)                  # its peak shows before the next start is judged
            continue
        time.sleep(20)
    for t in threads:
        t.join()
    out = os.path.join(ROOT, NRR.RUNS[a.drone], a.part, f"rr_field_{a.tag}.json")
    old = {r["variant"]: r for r in (json.load(open(out)).get("rows", []) if os.path.exists(out) else [])}
    for v in a.variants.split(","):                      # a later call of the same tag adds its variants to the field
        if v:
            old[v] = dict(variant=v, budget=a.budget, **row(a.drone, a.part, f"rr_{v}_{a.tag}", a.tl))
    rows = list(old.values())
    json.dump(dict(drone=a.drone, part=a.part, h=a.h, gen_scale=a.gen_scale, tl=a.tl, rows=rows), open(out, "w"), indent=1)
    for r in sorted(rows, key=lambda r: (r["worst"] is None, r["worst"] or 9)):
        NRR.log(f"{r['variant']:8s} {r['mass_g']} g (drawn {r['drawn_g']}), worst {r['worst']} (drawn {r['worst_drawn']}), gate {r['gate']}, "
                f"wall2 {r['wall2']}, accepted {r['accepted']}, {r['s']} s, {r['peak_gb']} GB, stopped {r.get('stop')} at it {r.get('its')} "
                f"beta {r.get('beta')}{' HURRIED' if r.get('hurried') else ''}")
    NRR.log(f"field: {out}")


if __name__ == "__main__":
    main()
