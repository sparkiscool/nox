"""Attempt state for one topo job (.github/workflows/topo-attempt.yml), kept in <out>/gh_state.json.

python3 duet/gh_runs/state.py gate              -> prints go=true|false and prev=<state> for $GITHUB_OUTPUT
python3 duet/gh_runs/state.py record <rc> <s>   -> writes the outcome of this attempt, exits 0 only when done

States: done (rc 0), timeout (hit its minutes), oom (killed for memory), failed (any other error: not retried, it would
fail the same way), capped (timeout or oom on the last attempt). A later attempt in the same workflow run resumes a
timeout or oom from the checkpoints the cache brought back, and skips done, failed and capped."""
import json, os, re, sys, time

OUT = os.environ["OUT"]
FN = os.path.join(OUT, "gh_state.json")
RUN = os.environ.get("GITHUB_RUN_ID", "")
FINAL = {"done", "failed", "capped"}
OOM = re.compile(r"MemoryError|Unable to allocate|Out of memory|\bKilled\b|\brc (-9|137)\b")


def load():
    try:
        return json.load(open(FN))
    except Exception:
        return {}


def gate():
    s = load()
    mine = s.get("run_id") == RUN
    prev = s.get("state", "none") if mine else "none"
    go = not (mine and prev in FINAL)
    print(f"go={'true' if go else 'false'}")
    print(f"prev={prev}")
    print(f"gate: attempt {os.environ.get('ATTEMPT')} prev {prev} -> {'run' if go else 'skip'}", file=sys.stderr)


def record(rc, secs):
    tail = ""
    try:
        log = open(os.path.join(OUT, "gh_run.log"), errors="replace").read()
        tail = log[log.rfind("== attempt"):][-20000:]               # this attempt's part of the log only
    except Exception:
        pass
    minutes = float(os.environ.get("MINUTES", 340))
    if rc == 0 and not OOM.search(tail):        # a job script that runs on after its engine was killed still counts as oom
        st = "done"
    elif rc == 0:
        st = "oom"
    elif rc == 124 or secs >= minutes * 60 - 30:
        st = "timeout"
    elif rc in (137, 9) or OOM.search(tail):
        st = "oom"
    else:
        st = "failed"
    last = os.environ.get("LAST", "false") == "true"
    if st in ("timeout", "oom") and last:
        st = "capped"
    s = load() if load().get("run_id") == RUN else {}
    hist = s.get("history", []) + [{"attempt": int(os.environ.get("ATTEMPT", 1)), "rc": rc, "s": secs, "state": st}]
    s = {"state": st, "rc": rc, "attempt": hist[-1]["attempt"], "run_id": RUN, "name": os.environ.get("NAME"),
         "at": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()), "history": hist}
    os.makedirs(OUT, exist_ok=True)
    json.dump(s, open(FN, "w"), indent=1)
    print(f"state {st} (rc {rc}, {secs} s, attempt {s['attempt']})")
    sys.exit(0 if st == "done" else 1)


if __name__ == "__main__":
    if sys.argv[1] == "gate":
        gate()
    else:
        record(int(sys.argv[2]), int(sys.argv[3]))
