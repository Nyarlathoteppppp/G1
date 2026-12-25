#!/bin/bash
S=/tmp/claude-0/s/952302915169/scratchpad; P=$S/review2/cam
while pgrep -f "review2/cam/sims.sh" > /dev/null; do sleep 2; done
for seed in 0 1 3 4 5; do
echo "### corridor seed $seed"; bash $S/wt_run.sh /home/user/wt/r_cam $P/sim_adopt.py corridor --seed $seed --seconds 130 --rest 4 --tour 10,0 --tour 2,0 --tour 10,0 --tour 2,0 --tour 10,0 --tour 2,0 --tour 10,0 --tour 2,0
done
echo finished
