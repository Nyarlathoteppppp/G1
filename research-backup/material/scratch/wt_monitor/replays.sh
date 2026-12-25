#!/bin/bash
# replays of recorded simulated walks into the monitor, one after the other
cd /tmp/claude-0/s/952302915169/scratchpad/wt_monitor
R="bash ../wt_run.sh /home/user/wt/monitor $PWD/mon.py $PWD/"
for f in crossing1 factory5b rest7 office3; do
  for e in "0 0 0" "1 2 15" "-1 -2 -15"; do ${R}$f.pkl --quiet --error $e; done
done
for k in "0.5 1 5 45" "1 2 15 45" "2 4 30 45" "4 5 60 45" "0 0 30 45"; do
  for f in office3 factory5b; do ${R}$f.pkl --quiet --stop 130 --knock $k; done
done
for e in "0.5 1 5" "0.2 0.5 3" "0 0 10" "2 4 30" "3 5 40" "4 5 60"; do ${R}office3.pkl --quiet --stop 100 --error $e; done
