#!/bin/bash
S=/tmp/claude-0/s/952302915169/scratchpad; P=$S/review2/cam
while pgrep -f "review2/cam/faults.sh" > /dev/null || pgrep -f "review2/cam/run5.sh" > /dev/null; do sleep 2; done
echo "### arms, covered, dark"; bash $S/wt_run.sh /home/user/wt/r_cam $P/arm.py 3
echo "### fix in the office"; bash $S/wt_run.sh /home/user/wt/r_cam $P/corridor_adopt.py 3 --scene office --seconds 110 --legs 0.91 --tour 11.3,2.4 --tour 10.8,-2.4 --tour 5.5,-2.1 --tour 0,0
echo finished
