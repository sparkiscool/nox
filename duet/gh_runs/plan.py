"""Builds the topo workflow's job matrix (.github/workflows/topo.yml): every run in each run list that this push added or
changed, or in the lists named by a manual dispatch. Prints matrix=<json> for $GITHUB_OUTPUT."""
import json, os, re, subprocess, sys

HERE = "duet/gh_runs"


def changed_lists():
    named = os.environ.get("LISTS", "").split()
    if named:
        return named
    before = os.environ.get("BEFORE", "")
    if before and not re.fullmatch(r"0+", before):
        rng = [before, "HEAD"]
    else:                                    # a new branch: the last commit only
        rng = ["HEAD~1", "HEAD"]
    # only lists changed by commits made on this branch itself: a list that arrives through a merge (a worker merging the
    # integration branch, or the other way round) belongs to the branch that launched it and must not run twice
    out = subprocess.run(["git", "log", "--first-parent", "--no-merges", "--name-only", "--format=", "--diff-filter=AM",
                          "..".join(rng), "--", f"{HERE}/*.json"], capture_output=True, text=True).stdout
    return sorted({p for p in out.split() if p.endswith(".json") and os.path.exists(p)})


def main():
    jobs, seen = [], set()
    for path in changed_lists():
        try:
            runs = json.load(open(path))["runs"]
        except Exception as e:                # a bad list fails loudly in the plan job
            sys.exit(f"{path}: {e}")
        for r in runs:
            name = re.sub(r"[^A-Za-z0-9._-]", "_", r["name"])
            if name in seen:
                sys.exit(f"{path}: run name {name} twice")
            seen.add(name)
            jobs.append({"name": name, "cmd": r["cmd"], "out": r["out"], "minutes": min(int(r.get("minutes", 340)), 340)})
    print(f"plan: {len(jobs)} runs from {changed_lists()}", file=sys.stderr)
    print("matrix=" + json.dumps(jobs[:256]))


if __name__ == "__main__":
    main()
