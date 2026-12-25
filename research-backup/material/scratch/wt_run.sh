#!/bin/bash
# wt_run.sh WORKTREE module|file.py [args]: runs a module (or a script) against one working copy
W=$1; M=$2; shift 2; export OMP_NUM_THREADS=1 PYTHONPATH=$W PYTHONSAFEPATH=1; cd /home/user/work
case $M in *.py) exec /home/user/venvs/rt/bin/python $M "$@" ;; *) exec /home/user/venvs/rt/bin/python -m $M "$@" ;; esac
