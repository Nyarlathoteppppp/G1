#!/bin/bash
S=/tmp/claude-0/s/952302915169/scratchpad; P=$S/review2/cam
while pgrep -f "cam/next5.sh" > /dev/null; do sleep 2; done
bash $S/wt_run.sh /home/user/wt/r_cam $P/why_lost.py factory "hands 8 %" clean
bash $S/wt_run.sh /home/user/wt/r_cam $P/why_lost.py forward "grey arms 15 %" clean
echo finished
