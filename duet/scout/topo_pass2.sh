#!/bin/bash
# Pass 2 of the Duet Scout topology (after the merge of the mounts and bumper design): stop pass 1, build every pass-2 setup on the
# merged design.py (node seats from duet/lib/bumper.py, design.py's finished sockets and screws, the core's interfaces, the rear
# foot B3 with its laps), then the queue to the 14:30 UTC hard end.
#   setsid nohup duet/scout/topo_pass2.sh > runs/duet_scout_topo/_pass2.log 2>&1 &
cd "$(dirname "$0")/../.."
echo "$(date -u +%H:%M:%S) pass 2: stopping pass 1"
pkill -f "topo_queue.py --pass pass1" ; pkill -f "topo_core_b.sh" ; pkill -f "p2m_smoke.sh"
pkill -f "topo_run.py .* --pass pass1" ; pkill -f "topo_run.py .* --pass p2m"
echo "$(date -u +%H:%M:%S) pass 2: setups"
OMP_NUM_THREADS=1 python3 duet/scout/topo_prep.py --pass pass2 --bumper > runs/duet_scout_topo/_prep_pass2.log 2>&1 || { echo "prep failed"; tail -20 runs/duet_scout_topo/_prep_pass2.log; exit 1; }
grep -E "^[A-Za-z0-9]+ \{|to_tm" runs/duet_scout_topo/_prep_pass2.log
echo "$(date -u +%H:%M:%S) pass 2: queue"
python3 duet/scout/topo_queue.py --pass pass2 --deadline 14:30 > runs/duet_scout_topo/_queue_pass2.log 2>&1
echo "$(date -u +%H:%M:%S) pass 2: done"
