#!/bin/bash
# pace.sh OUT FILE SECONDS SCALE: both variants side by side, so that they see the same load of the machine
cd /tmp/claude-0/s/952302915169/scratchpad/wt_monitor
export OMP_NUM_THREADS=1
R="bash ../wt_run.sh /home/user/wt/monitor $PWD/pace.py $PWD/$2"
AT=$(( $(date +%s) + 45 ))
$R off $3 --scale $4 --at $AT >> $1 2>&1 &
$R watch $3 --scale $4 --at $AT >> $1 2>&1
wait
