#!/bin/bash
# pacen.sh OUT FILE SECONDS FROM NICE "ARGS" "ARGS" ...: variants side by side
cd /tmp/claude-0/s/952302915169/scratchpad/wt_monitor
export OMP_NUM_THREADS=1
OUT=$1 FILE=$PWD/$2 S=$3 FROM=$4 N=$5; shift 5
AT=$(( $(date +%s) + 60 ))
for v in "$@"; do set -- $v; m=$1; shift; nice -n $N bash ../wt_run.sh /home/user/wt/monitor $PWD/pace.py $FILE $m $S --at $AT --from $FROM "$@" >> $OUT 2>&1 & done
wait
