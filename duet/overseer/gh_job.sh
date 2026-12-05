#!/bin/bash
# One Overseer pass5 part run as a GitHub Actions job (duet/gh_runs/overseer_topo.json, Spark 5 Dec: every V2 run on GitHub's
# runners): the engine (topo_run.py, pypardiso there), then the h 1.0 rating on the requirement cases (topo_rate.py, the final
# word) and nox/solid_check.py on the exact print file at erode 0.9 (the gate) and 1.0 (no wall under 2.0), all into the run's
# out folder, so the artifact carries everything the pass reads. Threads are left at the runner's 4 cores.
#   bash duet/overseer/gh_job.sh <part> <tag or -> <gen scale> <time limit s> [topo_run args ...]
set -u
P=$1; TAG=$2; G=$3; TL=$4; shift 4
[ "$TAG" = "-" ] && TAG=""
PS=${GH_PASS:-pass5}      # GH_PASS=pass6 (the system pass, 5 Dec) picks another pass's setups
RUN=$PS${TAG:+_$TAG}
OUT=duet/overseer/topo_runs/$P/$RUN
mkdir -p "$OUT"
echo "gh_job $P $RUN gen x$G time limit $TL s $(date -u +%FT%TZ)"
python3 -u duet/overseer/topo_run.py "$P" --pass "$PS" --gen-scale "$G" --time-limit "$TL" ${TAG:+--tag "$TAG"} "$@"
TRC=$?
echo "topo_run rc $TRC $(date -u +%FT%TZ)"
if [ -f "$OUT/$P.stl" ]; then
  python3 -u duet/overseer/topo_rate.py "$P" --pass "$PS" --h 1.0 --mesh "$OUT/$P.stl" --tag "$RUN" --mem-gb 12 \
    --copy-to "$OUT/rate.json"
  echo "topo_rate rc $? $(date -u +%FT%TZ)"
fi
if [ -f "$OUT/${P}_print.stl" ]; then
  python3 nox/solid_check.py "$OUT/${P}_print.stl" > "$OUT/solid_print.txt" 2>&1
  echo "solid_check rc $?" | tee -a "$OUT/solid_print.txt"
  python3 nox/solid_check.py "$OUT/${P}_print.stl" --erode 1.0 > "$OUT/solid_print_e10.txt" 2>&1
  echo "solid_check erode 1.0 rc $?" | tee -a "$OUT/solid_print_e10.txt"
fi
echo "gh_job done $(date -u +%FT%TZ)"
exit $TRC       # the engine's own end decides the attempt's state (duet/gh_runs/state.py)
