#!/bin/bash
D=/tmp/claude-0/s/952302915169/scratchpad/wt_find
R="bash $D/../wt_run.sh /home/user/wt/find $D/rec.py"
$R new 7 --save --out $D/b_new7.pkl --t0 0 --t1 0 --log $D/base.jsonl > $D/b_new7.txt 2>&1
$R new 8 --save --out $D/b_new8.pkl --t0 0 --t1 0 --log $D/base.jsonl > $D/b_new8.txt 2>&1
$R moved 8 --out $D/b_moved8.pkl --t0 80 --t1 240 --log $D/base.jsonl > $D/b_moved8.txt 2>&1
$R moved 7 --out $D/b_moved7.pkl --t0 0 --t1 240 --log $D/base.jsonl > $D/b_moved7.txt 2>&1
$R new 2 --out $D/b_new2.pkl --t0 40 --t1 140 --log $D/base.jsonl > $D/b_new2.txt 2>&1
echo done > $D/queue1.done
