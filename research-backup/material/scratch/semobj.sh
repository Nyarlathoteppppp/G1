#!/bin/bash
# semobj.sh OUT STAGE args...
O=/tmp/claude-0/s/952302915169/scratchpad; out=$1; shift
echo 5 > /proc/self/autogroup
cd $O; exec /home/user/venvs/semantic_memory/bin/python -I -c "import sys; sys.path.insert(0,'/home/user/G1'); m='realtime.benchmarks.semantic_objects'; sys.argv=[m]+sys.argv[1:]; import runpy; runpy.run_module(m, run_name='__main__', alter_sys=True)" "$@" > $out 2>&1
