#!/bin/bash
cd /tmp/claude-0/s/952302915169/scratchpad/wt_monitor
R="bash ../wt_run.sh /home/user/wt/monitor $PWD/rec.py"
$R crossing --seed 1 --max-time 100 --out $PWD/crossing1.pkl > rec_crossing1.log 2>&1
$R office --seed 5 --max-time 100 --camera factory --out $PWD/factory5.pkl > rec_factory5.log 2>&1
