"""Pull topo workflow results back from GitHub (.github/workflows/topo.yml).

python3 duet/gh_runs/pull.py [--branch B] [--run ID] [--no-download]
Prints the branch's latest topo workflow run and each job's state, then unpacks every artifact of that run into the
`out` folder its run list names (duet/gh_runs/*.json on this checkout). Over REST only (cloud boxes block GraphQL)."""
import argparse, glob, io, json, os, subprocess, sys, zipfile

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
    where = outs()
    for art in api(f"repos/{REPO}/actions/runs/{run['id']}/artifacts?per_page=100")["artifacts"]:
        out = where.get(art["name"])
        if not out or art.get("expired"):
            print(f"  skip artifact {art['name']} ({'expired' if art.get('expired') else 'no list names it'})")
            continue
        z = zipfile.ZipFile(io.BytesIO(api(f"repos/{REPO}/actions/artifacts/{art['id']}/zip", raw=True)))
        dest = os.path.join(ROOT, out)
        os.makedirs(dest, exist_ok=True)
        z.extractall(dest)
        print(f"  {art['name']} -> {out} ({len(z.namelist())} files)")


if __name__ == "__main__":
    main()
