#!/bin/bash
# pace2.sh OUT FILE SECONDS SCALE FROM NICE: without and with the monitor, side by side, both ahead of the unrelated load
cd /tmp/claude-0/s/952302915169/scratchpad/wt_monitor
export OMP_NUM_THREADS=1
R="nice -n -10 bash ../wt_run.sh /home/user/wt/monitor $PWD/pace.py $PWD/$2"
AT=$(( $(date +%s) + 50 ))
$R off $3 --scale $4 --at $AT --from $5 >> $1 2>&1 &
$R watch $3 --scale $4 --at $AT --nice $6 --from $5 >> $1 2>&1
wait
