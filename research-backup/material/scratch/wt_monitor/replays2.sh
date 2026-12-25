#!/bin/bash
cd /tmp/claude-0/s/952302915169/scratchpad/wt_monitor
R="bash ../wt_run.sh /home/user/wt/monitor $PWD/mon.py $PWD/"
for e in "2 4 30" "3 5 40" "4 5 60"; do ${R}factory5b.pkl --quiet --stop 130 --error $e; done
