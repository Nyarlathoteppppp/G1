#!/bin/bash
S=/tmp/claude-0/s/952302915169/scratchpad; P=$S/review2/cam
while pgrep -f "review2/cam/replay.sh" > /dev/null; do sleep 2; done
for seed in 3 5; do echo "### grey arms, carried box, seed $seed"; bash $S/wt_run.sh /home/user/wt/r_cam $P/arm.py $seed --only "grey arms 15 %" "grey arms 15 % swinging" "carried box 25 %"; done
echo finished
