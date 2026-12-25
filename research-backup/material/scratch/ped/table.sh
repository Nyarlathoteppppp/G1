#!/bin/bash
# table.sh DIR BASE NAME...: pairs of BASE with each NAME, per scene
O=/tmp/claude-0/s/952302915169/scratchpad; D=$1 B=$2; shift 2
for s in crossing passage crowd conflict; do for n in "$@"; do [ -s $D/${n}_$s.jsonl ] && { echo "== $s: $B -> $n"; /home/user/venvs/rt/bin/python $O/ped/pair.py $D/${B}_$s.jsonl $D/${n}_$s.jsonl; }; done; done
