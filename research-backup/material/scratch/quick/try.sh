#!/bin/bash
# the last command of the quick start, exactly as printed on the front page, watched for 230 s
O=/tmp/claude-0/s/952302915169/scratchpad; cd $O/quick/G1
unset G1RT_VENV G1RT_BUILD G1_RL_GYM
timeout -s INT 230 bash realtime/run.sh sim office --detector color --find extinguisher > $O/quick/sim.txt 2>&1 &
sleep 75; node $O/pm/shot.js 8765 20 $O/quick/view1.png
sleep 40; bash realtime/run.sh status --prefix sim_ > $O/quick/status.txt 2>&1
wait; echo "sim ended"; tail -c 2500 $O/quick/sim.txt
