#!/bin/bash
# the detour of "again 4": recorded with the unmodified code, then with the final code on the same map
D=/tmp/claude-0/s/952302915169/scratchpad/wt_find
while [ ! -e $D/queue5.done ]; do sleep 5; done
bash $D/../wt_run.sh $D/base $D/rec.py new 4 --save --quiet --log $D/q6.jsonl --maps $D/mapsB > $D/q6_new4.txt 2>&1
bash $D/../wt_run.sh $D/base $D/rec.py again 4 --quiet --log $D/q6.jsonl --out $D/q6_base_again4.pkl --maps $D/mapsB > $D/q6_base_again4.txt 2>&1
bash $D/../wt_run.sh $D/snap4 $D/rec.py again 4 --quiet --log $D/q6.jsonl --out $D/q6_final_again4.pkl --maps $D/mapsB > $D/q6_final_again4.txt 2>&1
touch $D/queue6.done
