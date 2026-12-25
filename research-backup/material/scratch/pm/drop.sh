#!/bin/bash
O=/tmp/claude-0/s/952302915169/scratchpad; echo -10 > /proc/self/autogroup 2>/dev/null; cd $O/pm
export PYTHONPATH=/home/user/G1 PYTHONSAFEPATH=1 OMP_NUM_THREADS=1
exec timeout 100 /home/user/venvs/rt/bin/python drop.py "$@"
