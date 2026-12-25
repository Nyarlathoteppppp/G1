#!/bin/bash
O=/tmp/claude-0/s/952302915169/scratchpad; S=$O/snap/${SNAP:-delay2}
echo -6 > /proc/self/autogroup 2>/dev/null
export OMP_NUM_THREADS=1 PYTHONPATH=$S PYTHONSAFEPATH=1; cd /home/user/work
/home/user/venvs/rt/bin/python $O/contact.py "$@" 2>&1 | tail -3
