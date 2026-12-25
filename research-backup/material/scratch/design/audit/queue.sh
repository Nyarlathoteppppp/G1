#!/bin/bash
# queue.sh: my series one after the other, one process of less than two minutes at a time
O=/tmp/claude-0/s/952302915169/scratchpad; A=$O/design/audit
while read -r line; do
  [ -z "$line" ] && continue
  while true; do
    L=$(bash $O/wt_run.sh $A/snap $A/series.py $line 2>&1 | tail -1); echo "$line: $L"
    case "$L" in "left 0 "*) break ;; "left "*) ;; *) echo "stopped"; break ;; esac
  done
done < $A/queue.txt
echo finished
