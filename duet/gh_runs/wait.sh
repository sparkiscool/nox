#!/bin/bash
# Waits shell-side (no Claude usage) until a topo workflow run completes, then prints each job's result.
# duet/gh_runs/wait.sh <run id>   or   duet/gh_runs/wait.sh --branch <branch>   (that branch's newest topo run)
# Start it as one background command after a push; it ends when the run does, which is the one time to read results.
if [ "$1" = "--branch" ]; then
  sleep 20
  RUN=$(gh api "repos/sparkiscool/nox/actions/workflows/topo.yml/runs?branch=$2&per_page=1" --jq '.workflow_runs[0].id')
else RUN=$1; fi
[ -n "$RUN" ] || { echo "no topo run found"; exit 1; }
while true; do
  s=$(gh api repos/sparkiscool/nox/actions/runs/$RUN --jq '.status+" "+(.conclusion//"")' 2>/dev/null)
  case "$s" in completed*) echo "run $RUN $s"; gh api "repos/sparkiscool/nox/actions/runs/$RUN/jobs?per_page=100" --jq '.jobs[] | .name+" "+.status+" "+(.conclusion//"")'; exit 0;; esac
  sleep 120
done
