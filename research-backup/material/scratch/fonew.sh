#!/bin/bash
# fonew.sh SEED TASK...: tasks of find_object for one seed with the working tree
O=/tmp/claude-0/s/952302915169/scratchpad; s=$1; shift; t=""; for k in "$@"; do t="$t --task $k"; done
rm -f $O/fo/one_$s.jsonl; bash $O/mod.sh $O/fo/one_$s.txt realtime.benchmarks.find_object --first $s --runs 1 --jobs 1 $t --tmp $O/fo --log $O/fo/one_$s.jsonl
python3 $O/fosum.py $O/fo/one_$s.jsonl all; tail -3 $O/fo/one_$s.txt | grep -v '^{' | tail -5
