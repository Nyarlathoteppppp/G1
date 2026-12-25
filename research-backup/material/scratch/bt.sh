#!/bin/bash
# bt.sh: relocalisation check on three real sequences, current code
O=/tmp/claude-0/s/952302915169/scratchpad; echo -5 > /proc/self/autogroup 2>/dev/null
export OMP_NUM_THREADS=1 PYTHONPATH=/home/user/G1 PYTHONSAFEPATH=1; cd /home/user/work
for m in 2024-11-11-16-14-23 2024-11-18-17-13-09 2024-12-09-09-41-46; do /home/user/venvs/rt/bin/python $O/backend_test2.py $m; done > $O/bt_new.txt 2>&1
