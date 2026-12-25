#!/bin/bash
# ab.sh NAME args...: the same experiment with the old code (frozen copy) and the new code
O=/tmp/claude-0/s/952302915169/scratchpad; n=$1; shift
export OMP_NUM_THREADS=1
(cd /home/user/wt/review && PYTHONPATH=/home/user/wt/review timeout 900 /home/user/venvs/rt/bin/python $O/review/search/$n.py "$@" > $O/q20/$n.$(echo "$*" | tr ' ' _).old.txt 2>&1) &
(cd /home/user/G1 && PYTHONPATH=/home/user/G1 timeout 900 /home/user/venvs/rt/bin/python $O/q20/$n.py "$@" > $O/q20/$n.$(echo "$*" | tr ' ' _).new.txt 2>&1) &
wait
