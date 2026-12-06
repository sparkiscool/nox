#!/bin/bash
# Round 8 (5 Dec): one Overseer part's GitHub job (gh_job.sh: the engine, the h 1.0 rating into rate.json, nox/solid_check.py on the
# print file), then the job's own verdict (topo_verdict.py: the rating at the layer rule 0.585, the split check, nox/solid_check.py
# plain and at erode 1.0 on the print file and on its x-mirror) into <out>/verdict.json. Same arguments as gh_job.sh; the engine's
# rc stays the job's (duet/gh_runs/state.py).
#   GH_PASS=pass8 bash duet/overseer/gh_job_verdict.sh carrier g100 1.0 9000 --set body_conn=6
set -u
bash duet/overseer/gh_job.sh "$@"
RC=$?
PS=${GH_PASS:-pass5}; TAG=$2; [ "$TAG" = "-" ] && TAG=""
python3 -u duet/overseer/topo_verdict.py "duet/overseer/topo_runs/$1/$PS${TAG:+_$TAG}" "$1"
echo "topo_verdict rc $? $(date -u +%FT%TZ)"
exit $RC
