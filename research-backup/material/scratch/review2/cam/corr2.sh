#!/bin/bash
S=/tmp/claude-0/s/952302915169/scratchpad; P=$S/review2/cam
while pgrep -f "review2/cam/sims.sh" > /dev/null; do sleep 2; done
run() { bash $S/wt_run.sh /home/user/wt/r_cam $P/corridor_adopt.py "$@"; }
run 0 --seconds 110 --legs 0.91
run 1 --seconds 110
run 2 --seconds 110 --legs 0.91
run 3 --seconds 110
run 4 --seconds 110 --legs 0.91
echo finished
