#!/bin/bash
# manyloop.sh ARGS of many.py: repeats until nothing is left, one process of less than two minutes at a time
O=/tmp/claude-0/s/952302915169/scratchpad; A=$O/design/audit
while true; do
  L=$(bash $O/wt_run.sh $A/snap $A/many.py "$@" 2>&1 | tail -1); echo "$L"
  case "$L" in "left 0 "*) break ;; "left "*) ;; *) echo "stopped: $L"; exit 1 ;; esac
done
