#!/bin/bash
# Pass 3 of the Duet Scout topology (structure review, 3 Dec; step 22): the core with 13 deep arm sockets, their end moments and the
# straight-down hit; the rear foot B3 and the core's lap with 12 x 12 bars; the floor nodes B0 to B7 clear of the R 21 domes.
# Builds those setups on the merged design.py, then the queue to the deadline (UTC hh:mm, first argument).
#   setsid nohup duet/scout/topo_pass3.sh 18:00 > runs/duet_scout_topo/_pass3.log 2>&1 &
cd "$(dirname "$0")/../.."
DL="${1:-18:00}"
PARTS="core,B3,B0,B1,B2,B7"
echo "$(date -u +%H:%M:%S) pass 3: setups ($PARTS)"
OMP_NUM_THREADS=1 nice -n 10 flock /tmp/claude-0/heavy.lock python3 duet/scout/topo_prep.py --pass pass3 --pass3 --only "$PARTS" > runs/duet_scout_topo/_prep_pass3.log 2>&1 || { echo "prep failed"; tail -20 runs/duet_scout_topo/_prep_pass3.log; exit 1; }
grep -E "^[A-Za-z0-9]+ \{|to_tm" runs/duet_scout_topo/_prep_pass3.log
echo "$(date -u +%H:%M:%S) pass 3: queue to $DL"
nice -n 10 flock /tmp/claude-0/heavy.lock python3 duet/scout/topo_queue.py ${PARTS//,/ } --pass pass3 --deadline "$DL" > runs/duet_scout_topo/_queue_pass3.log 2>&1
echo "$(date -u +%H:%M:%S) pass 3: done"
