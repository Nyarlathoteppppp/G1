#!/bin/bash
# dds.sh TAG SCENE [args...]
O=/tmp/claude-0/s/952302915169/scratchpad; tag=$1; shift
echo -5 > /proc/self/autogroup
cd $O; OMP_NUM_THREADS=1 timeout 280 /home/user/venvs/rt/bin/python -I -c "import sys; sys.path.insert(0,'/home/user/G1'); sys.argv=['dds_loop']+sys.argv[1:]; import runpy; runpy.run_module('realtime.benchmarks.dds_loop', run_name='__main__')" "$@" --dds-python /home/user/venvs/g1_adapter/bin/python --log $O/dds_$tag > $O/dds_$tag.txt 2>&1
