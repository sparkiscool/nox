"""Print one line per finished smoke or run and per queue event (for a watcher); exits when the queue process is gone.
  python3 duet/scout/topo_watch.py [pass1]"""
import os, sys, json, glob, time, subprocess

HERE = os.path.dirname(os.path.abspath(__file__))
RUNS = os.path.join(os.path.dirname(os.path.dirname(HERE)), "runs", "duet_scout_topo")
pas = sys.argv[1] if len(sys.argv) > 1 else "pass1"
seen = set()
while True:
    for f in sorted(glob.glob(os.path.join(RUNS, "*", pas + "*", "summary.json"))):
        k = (f, os.path.getmtime(f))
        if k in seen:
            continue
        seen.add(k)
        s = json.load(open(f))
        g = (s.get("gate") or {})
        print(f"RUN {f.split(os.sep)[-3]}/{f.split(os.sep)[-2]} h {s.get('h')} accepted {s.get('accepted')} gate "
              f"{(g.get('gate') or {}).get('ok')} wall2 {(g.get('wall2') or {}).get('ok')} mass {s.get('mass_drawn_g')} -> {s.get('mass_topo_g')} "
              f"worst {s.get('worst_drawn')} -> {s.get('worst_topo')} status {s.get('status')} {str(s.get('fail') or '')[:200]}", flush=True)
    q = os.path.join(RUNS, f"_queue_{pas}.log")
    if os.path.exists(q):
        for ln in open(q).read().splitlines():
            if ln not in seen and any(w in ln for w in ("started", "ended", "not started", "queue done")):
                seen.add(ln); print("Q", ln, flush=True)
    if not subprocess.run(["pgrep", "-f", "topo_queue.py"], capture_output=True).stdout.strip():
        print("QUEUE PROCESS GONE", flush=True)
        break
    time.sleep(15)
