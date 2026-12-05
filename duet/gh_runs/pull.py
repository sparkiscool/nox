"""Pull topo workflow results back from GitHub (.github/workflows/topo.yml).

python3 duet/gh_runs/pull.py [--branch B] [--run ID] [--no-download]
Prints the branch's latest topo workflow run and each job's state, then pulls the branch: every finished job has
committed its out folder onto it (artifact downloads are blocked from the cloud boxes). Over REST only (cloud boxes block
GraphQL)."""
import argparse, glob, json, os, subprocess, sys

REPO = "sparkiscool/nox"
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def api(path, raw=False):
    r = subprocess.run(["gh", "api", path], capture_output=True)
    if r.returncode:
        sys.exit(f"gh api {path}: {r.stderr.decode()[:300]}")
    return r.stdout if raw else json.loads(r.stdout)


def outs():
    m = {}
    for f in glob.glob(os.path.join(ROOT, "duet/gh_runs/*.json")):
        for r in json.load(open(f)).get("runs", []):
            m[r["name"]] = r["out"]
    return m


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--branch")
    ap.add_argument("--run", type=int)
    ap.add_argument("--no-download", action="store_true")
    a = ap.parse_args()
    if a.run:
        run = api(f"repos/{REPO}/actions/runs/{a.run}")
    else:
        br = a.branch or subprocess.run(["git", "-C", ROOT, "branch", "--show-current"], capture_output=True,
                                        text=True).stdout.strip()
        runs = api(f"repos/{REPO}/actions/workflows/topo.yml/runs?branch={br}&per_page=1")["workflow_runs"]
        if not runs:
            sys.exit(f"no topo runs on {br}")
        run = runs[0]
    print(f"run {run['id']} {run['head_sha'][:8]} {run['status']} {run.get('conclusion')} {run['html_url']}")
    jobs = api(f"repos/{REPO}/actions/runs/{run['id']}/jobs?per_page=100")["jobs"]
    for j in jobs:
        print(f"  {j['name']:<40} {j['status']:<12} {j.get('conclusion') or ''}")
    if a.no_download:
        return
    br = run["head_branch"]
    r = subprocess.run(["git", "-C", ROOT, "pull", "--no-edit", "-q", "origin", br], capture_output=True, text=True)
    print(f"git pull origin {br}: {'ok' if r.returncode == 0 else r.stderr.strip()[:300]}")
    for name, out in sorted(outs().items()):                 # how each job ended (duet/gh_runs/state.py)
        f = os.path.join(ROOT, out, "gh_state.json")
        if os.path.exists(f):
            s = json.load(open(f))
            print(f"  {name:<40} {s.get('state'):<8} attempt {s.get('attempt')} run {s.get('run_id')}")

if __name__ == "__main__":
    main()
