#!/bin/bash
# ablation: new 9 with the planner fix only (old viewing places, old local field); starts when the final runs are through
D=/tmp/claude-0/s/952302915169/scratchpad/wt_find
while [ ! -e $D/queue4.done ]; do sleep 5; done
bash $D/../wt_run.sh $D/snapB $D/rec.py new 9 --log $D/ablation.jsonl --out $D/abl_new9.pkl --t0 40 --t1 240 --maps $D/mapsB > $D/abl_new9.txt 2>&1
touch $D/queue5.done
