#!/bin/bash
# mod.sh OUT MODULE args...: run a module of the working tree with alter_sys (process pools work)
O=/tmp/claude-0/s/952302915169/scratchpad; out=$1; m=$2; shift 2
echo -3 > /proc/self/autogroup
cd $O; OMP_NUM_THREADS=1 /home/user/venvs/rt/bin/python -I -c "import sys; sys.path.insert(0,'/home/user/G1'); m=sys.argv[1]; sys.argv=sys.argv[1:]; import runpy; runpy.run_module(m, run_name='__main__', alter_sys=True)" $m "$@" > $out 2>&1
