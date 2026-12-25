#!/bin/bash
# first runs with the fixes of steps 1-3, one simulation at a time; a snapshot of the code, so that editing goes on
D=/tmp/claude-0/s/952302915169/scratchpad/wt_find
S=$D/snap3; mkdir -p $S; cp -r /home/user/wt/find/realtime $S/
run() { bash $D/../wt_run.sh $S $D/rec.py "$@"; }
mkdir -p $D/maps3
run new 9 --quiet --maps $D/maps3 --save --log $D/s3.jsonl --out $D/s3_new9.pkl --t0 40 --t1 240 > $D/s3_new9.txt 2>&1
run moved 7 --maps $D/maps --log $D/s3.jsonl --out $D/s3_moved7.pkl --t0 60 --t1 240 > $D/s3_moved7.txt 2>&1
run moved 8 --maps $D/maps --log $D/s3.jsonl --out $D/s3_moved8.pkl --t0 60 --t1 240 > $D/s3_moved8.txt 2>&1
touch $D/queue3.done
