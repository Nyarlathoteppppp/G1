#!/bin/bash
# gap.sh TAG ROOT scene args... : lock-step closed loop from the given source tree
O=/tmp/claude-0/s/952302915169/scratchpad; tag=$1; root=$2; shift 2
echo -3 > /proc/self/autogroup
cd $O; OMP_NUM_THREADS=1 timeout 900 /home/user/venvs/rt/bin/python -I -c "import sys; sys.path.insert(0,'$root'); sys.argv=['closed_loop']+sys.argv[1:]; import runpy; runpy.run_module('realtime.simulation.closed_loop', run_name='__main__')" "$@" > $O/gap_$tag.txt 2>&1
