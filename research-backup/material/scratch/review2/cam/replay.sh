#!/bin/bash
S=/tmp/claude-0/s/952302915169/scratchpad; P=$S/review2/cam
while pgrep -f "review2/cam/next2.sh" > /dev/null; do sleep 2; done
bash $S/wt_run.sh /home/user/wt/r_cam $P/two_cameras.py 5 1
bash $S/wt_run.sh /home/user/wt/r_cam $P/two_cameras.py 6 0
rm -rf $P/replay_log $P/replay_out
bash $S/wt_run.sh /home/user/wt/r_cam $P/replay_prepare.py $P/replay_files
cd /home/user/wt/r_cam; export PYTHONPATH=. PYTHONSAFEPATH=1 OMP_NUM_THREADS=1
A="/home/user/venvs/rt/bin/python -m realtime.runtime.app"
timeout 200 $A run --sim office --camera forward --prefix rcam_ --duration 90 --record $P/replay_log --log $P/rec6
$A info $P/replay_log
echo "### replay with the right file"; timeout 200 $A run --replay $P/replay_log --camera $P/replay_files/right.toml --camera-size 320 240 --camera-monitor adopt --prefix rcamr_ --log $P/replay_right
echo "### replay with the wrong file"; timeout 200 $A run --replay $P/replay_log --camera $P/replay_files/wrong.toml --camera-size 320 240 --camera-monitor adopt --prefix rcamr_ --log $P/replay_wrong
echo finished
