#!/bin/bash
# queue3.sh FILE: my series one after the other, one process of less than two minutes at a time; "fixed" uses my copy with the changed local map
O=/tmp/claude-0/s/952302915169/scratchpad; A=$O/design/audit
while read -r line; do
  [ -z "$line" ] && continue
  case "$line" in fixed*) W=$A/snapfix ;; *) W=$A/snap ;; esac
  while true; do
    L=$(bash $O/wt_run.sh $W $A/series.py $line 2>&1 | tail -1); echo "$line: $L"
    case "$L" in "left 0 "*) break ;; "left "*) ;; *) echo "stopped"; break ;; esac
  done
done < $1
echo finished
