#!/bin/bash
# recloop.sh OUTDIR SEEDS...: records full runs one after the other, three per process
O=/tmp/claude-0/s/952302915169/scratchpad; A=$O/design/audit; D=$1; shift; mkdir -p $D
while [ $# -gt 0 ]; do
  bash $O/wt_run.sh $A/snap $A/rec.py $D ${@:1:3} >> $D/log.txt 2>&1
  shift $(( $# < 3 ? $# : 3 ))
done
echo done >> $D/log.txt
