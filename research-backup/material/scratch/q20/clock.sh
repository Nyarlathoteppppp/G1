#!/bin/bash
O=/tmp/claude-0/s/952302915169/scratchpad; export OMP_NUM_THREADS=1 PYTHONPATH=/home/user/G1; cd /home/user/G1
for h in 1.6 1.9 2.2; do timeout 900 /home/user/venvs/rt/bin/python $O/q20/exp_clock.py $h 150 > $O/q20/clock_$h.txt 2>&1; done
