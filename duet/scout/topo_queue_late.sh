#!/bin/bash
# start a second queue for parts the first one dropped, once fewer than 3 topo runs are on the box (one core stays free)
cd "$(dirname "$0")/../.."
pass=$1; shift
while true; do
  n=$(pgrep -fc "duet/scout/topo_run.py"); sleep 5; m=$(pgrep -fc "duet/scout/topo_run.py")
  if [ "$n" -lt 3 ] && [ "$m" -lt 3 ]; then break; fi; sleep 20
done
exec python3 duet/scout/topo_queue.py --pass "$pass" --deadline 13:30 --min-slots 1 --max-slots 1 "$@"
