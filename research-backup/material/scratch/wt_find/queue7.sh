#!/bin/bash
# are the runs with a stored map stable? the same two once more with the final code and the final maps
D=/tmp/claude-0/s/952302915169/scratchpad/wt_find
while [ ! -e $D/queue6.done ]; do sleep 5; done
for s in 7 8; do bash $D/../wt_run.sh $D/snap4 realtime.benchmarks.find_object --jobs 1 --tmp $D/final --log $D/repeat.jsonl --runs 1 --first $s --task moved >> $D/repeat.txt 2>&1; done
touch $D/queue7.done
