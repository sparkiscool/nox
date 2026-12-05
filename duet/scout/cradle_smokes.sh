#!/bin/bash
# The cradle field's smokes (4 Dec, the coordinator: light work, outside heavy.lock): each candidate's setup through topo_run.py
# --smoke --smoke-it 3, at most SLOTS at once, niced, one thread, each start only with 3 GB of disk free.
#   bash duet/scout/cradle_smokes.sh A B C D E2 E3 F      (SLOTS=2 by default)
cd "$(dirname "$0")/../.." || exit 1
SLOTS=${SLOTS:-2}
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
for code in "$@"; do
  while [ "$(pgrep -fc "duet/scout/topo_run.py cradle --pass crf")" -ge "$SLOTS" ]; do sleep 20; done
  while [ "$(df --output=avail -B1G / | tail -1 | tr -d ' ')" -lt 3 ]; do echo "$(date -u +%H:%M) waiting for disk"; sleep 60; done
  # memory (4 Dec: crfF's smoke, a 92k-cell grid, was OOM-killed with 3 others running): MEM_GB available first (DEFAULT 3.5)
  while [ "$(awk '/MemAvailable/ {print int($2 / 1048576 * 10)}' /proc/meminfo)" -lt "$(awk "BEGIN {print int(${MEM_GB:-3.5} * 10)}")" ]; do sleep 30; done
  echo "$(date -u +%H:%M) start crf$code"
  nice -n 10 python3 "$PWD/duet/scout/topo_run.py" cradle --pass "crf$code" --smoke --smoke-it 3 \
    > /dev/null 2> "runs/duet_scout_topo/_crf${code}_smoke.err" &
  sleep 30
done
wait
echo "$(date -u +%H:%M) all done"
