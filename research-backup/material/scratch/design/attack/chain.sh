#!/bin/bash
# chain.sh out.jsonl scene first count per 'SPEC|SPEC'  -- one process after the other, each short
A=/tmp/claude-0/s/952302915169/scratchpad/design/attack; O=$1; S=$2; F=$3; N=$4; P=$5
IFS='|' read -ra specs <<< "$6"
for ((k = F; k < F + N; k += P)); do for s in "${specs[@]}"; do
  timeout 119 bash /tmp/claude-0/s/952302915169/scratchpad/wt_run.sh $A/wt $A/seeds.py $S $k $P "$s" $O
done; done
