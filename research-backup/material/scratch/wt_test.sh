#!/bin/bash
# wt_test.sh WORKTREE [pytest args]: tests of one working copy
W=$1; shift; cd $W; export OMP_NUM_THREADS=1 PYTHONPATH=$W PYTHONSAFEPATH=1 G1_DDS_PYTHON=/home/user/venvs/g1_adapter/bin/python LINGBOT_NAVI_SOURCE=/home/user/robbyant/lingbot-navi G1_DESCRIPTION=/home/user/ref/unitreerobotics/unitree_ros/robots/g1_description
exec /home/user/venvs/rt/bin/python -m pytest -q -p no:cacheprovider "$@"
