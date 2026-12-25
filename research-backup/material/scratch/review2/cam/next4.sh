#!/bin/bash
S=/tmp/claude-0/s/952302915169/scratchpad; P=$S/review2/cam
while pgrep -f "review2/cam/next3.sh" > /dev/null; do sleep 2; done
bash $S/wt_run.sh /home/user/wt/r_cam $P/two_cameras.py 6 0 170
echo finished
