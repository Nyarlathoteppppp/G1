#!/bin/bash
# dev.sh <log> <module> [args]: runs a module of the odometry development copy
S=/home/user/work/lio_dev; L=$1; M=$2; shift 2; echo -8 > /proc/self/autogroup 2>/dev/null; export OMP_NUM_THREADS=1; cd $S
exec /home/user/venvs/rt/bin/python -I -c "import sys; sys.path.insert(0,'$S'); import runpy; sys.argv=['$M']+sys.argv[1:]; runpy.run_module('$M', run_name='__main__')" "$@" > $L 2>&1
