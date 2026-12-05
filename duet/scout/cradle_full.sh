#!/bin/bash
# The cradle field's full runs (4 Dec, the coordinator: the 2 or 3 best in full, on both finishes, behind heavy.lock), then
# whatever follows them in the same lock. Run under the lock:
#   setsid nohup flock /tmp/claude-0/heavy.lock bash duet/scout/cradle_full.sh > runs/duet_scout_topo/_crf_full.log 2>&1 &
# It reads runs/duet_scout_topo/_crf_full_queue.txt line by line, so finalists can be added while it runs:
#   cradle --pass crfE2 --time-limit 14400                 arguments to topo_run.py (one run; at most SLOTS at once)
#   after runs/duet_scout_topo/cradle/crfE2 cradle ...     waits for that run's summary.json first (the drawn finish's rebuild)
#   END                                                    no more runs: wait for them, then run each line below END as a command
# Each start waits for MEM_GB available (DEFAULT 3.5) and 3 GB of disk; niced, one thread.
cd "$(dirname "$0")/../.." || exit 1
Q=runs/duet_scout_topo/_crf_full_queue.txt
SLOTS=${SLOTS:-2}
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
n=0
while true; do
  line=$(grep -v '^#' "$Q" | grep -v '^ *$' | sed -n "$((n + 1))p")
  if [ -z "$line" ]; then sleep 60; continue; fi
  n=$((n + 1))
  [ "$line" = "END" ] && break
  args="$line"
  if [[ "$line" == after\ * ]]; then
    dep=$(echo "$line" | awk '{print $2}'); args=$(echo "$line" | cut -d' ' -f3-)
    while [ ! -f "$dep/summary.json" ]; do sleep 60; done
  fi
  while [ "$(jobs -rp | wc -l)" -ge "$SLOTS" ]; do sleep 30; done
  while [ "$(df --output=avail -B1G / | tail -1 | tr -d ' ')" -lt 3 ]; do echo "$(date -u +%H:%M) waiting for disk"; sleep 60; done
  while [ "$(awk '/MemAvailable/ {print int($2 / 1048576 * 10)}' /proc/meminfo)" -lt "$(awk "BEGIN {print int(${MEM_GB:-3.5} * 10)}")" ]; do sleep 30; done
  echo "$(date -u +%H:%M) start: $args"
  # shellcheck disable=SC2086
  nice -n 10 python3 "$PWD/duet/scout/topo_run.py" $args > /dev/null 2>> runs/duet_scout_topo/_crf_full.err &
  sleep 30
done
wait
echo "$(date -u +%H:%M) cradle full runs done"
sed -n '/^END$/,$p' "$Q" | tail -n +2 | grep -v '^#' | grep -v '^ *$' | while read -r cmd; do
  echo "$(date -u +%H:%M) then: $cmd"
  bash -c "$cmd"
done
echo "$(date -u +%H:%M) all done"
