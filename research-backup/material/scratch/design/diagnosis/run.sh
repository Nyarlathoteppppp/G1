#!/bin/bash
# run.sh ROOT script.py args: like wt_run.sh, with my own helpers on the path
D=/tmp/claude-0/s/952302915169/scratchpad/design/diagnosis; W=$1; shift
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONPATH=$W:$D PYTHONSAFEPATH=1 PYTHONDONTWRITEBYTECODE=1
exec nice -n 5 /home/user/venvs/rt/bin/python "$@"
