#!/bin/bash
# pace3.sh OUT FILE SECONDS SCALE FROM NICE NICE1 NICE2: loop at NICE without the monitor, with its thread at NICE1 and at NICE2, side by side
cd /tmp/claude-0/s/952302915169/scratchpad/wt_monitor
export OMP_NUM_THREADS=1
R="nice -n $6 bash ../wt_run.sh /home/user/wt/monitor $PWD/pace.py $PWD/$2"
AT=$(( $(date +%s) + 60 ))
$R off $3 --scale $4 --at $AT --from $5 >> $1 2>&1 &
$R watch $3 --scale $4 --at $AT --nice $7 --from $5 >> $1 2>&1 &
$R watch $3 --scale $4 --at $AT --nice $8 --from $5 >> $1 2>&1
wait
