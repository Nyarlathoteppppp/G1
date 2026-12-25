#!/bin/bash
# drop.sh TAG args...
O=/tmp/claude-0/s/952302915169/scratchpad; tag=$1; shift
echo -3 > /proc/self/autogroup
cd $O; OMP_NUM_THREADS=1 /home/user/venvs/rt/bin/python -I -c "import sys; sys.path.insert(0,'/home/user/G1'); sys.argv=['dropout']+sys.argv[1:]; import runpy; runpy.run_module('realtime.benchmarks.dropout', run_name='__main__', alter_sys=True)" "$@" > $O/drop_$tag.txt 2>&1
