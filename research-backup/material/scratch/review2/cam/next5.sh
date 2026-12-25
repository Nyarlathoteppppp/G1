#!/bin/bash
S=/tmp/claude-0/s/952302915169/scratchpad; P=$S/review2/cam
while pgrep -f "review2/cam/next3.sh" > /dev/null || pgrep -f "cam/next4.sh" > /dev/null; do sleep 2; done
for c in factory forward; do echo "### hands in the lower corners, camera $c"; bash $S/wt_run.sh /home/user/wt/r_cam $P/arm.py 3 --camera $c --only "hands 8 %" "hands 8 % swinging" "hands 4 % swinging"; done
echo finished
