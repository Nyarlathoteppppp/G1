#!/bin/bash
cd /tmp/claude-0/s/952302915169/scratchpad/wt_monitor
R="bash ../wt_run.sh /home/user/wt/monitor $PWD/real.py --seconds 335"
$R --from 20 100 180 260 --length 75 --cases 0 "+" knock > real_windows.log 2>&1
$R --cameras alphasense_front_center hdr_front --from 20 --cases 0 > real_long2.log 2>&1
