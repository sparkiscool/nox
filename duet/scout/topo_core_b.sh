#!/bin/bash
# core pass 1 variant b: the stage caps raised (pass 1 stopped at max_stage, it 60, 22 drawn bodies off the main body, 11:50 3 Dec).
# Waits for a free slot of the two (CPU rule), then runs with its time limit to end by 13:30 UTC less the build margin.
cd "$(dirname "$0")/../.."
L=runs/duet_scout_topo/_queue_pass1_core.log
while [ "$(pgrep -af duet/scout/topo_run.py | awk '$2 ~ /python/' | wc -l)" -ge 2 ]; do sleep 2; done
END=$(date -u -d "13:30" +%s); NOW=$(date -u +%s); TL=$(( END - NOW - 1080 )); [ $TL -gt 2400 ] && TL=2400
echo "$(date -u +%H:%M:%S) core: full run b (caps 10/25/25), time limit $TL s" >> $L
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 python3 duet/scout/topo_run.py core --pass pass1 --tag b --time-limit $TL \
  --set min_stage=10 --set max_stage=25 --set hold_stage=25 > /dev/null 2> runs/duet_scout_topo/_core_pass1_b.err
python3 - >> $L <<'PY'
import json; s=json.load(open("runs/duet_scout_topo/core/pass1_b/summary.json"))
print(__import__("time").strftime("%H:%M:%S", __import__("time").gmtime()), "core: ended b, accepted", s.get("accepted"), "mass", s.get("mass_drawn_g"), "->", s.get("mass_topo_g"), "worst", s.get("worst_drawn"), "->", s.get("worst_topo"), str(s.get("gate"))[:300])
PY
python3 duet/scout/topo_index.py > /dev/null 2>&1
