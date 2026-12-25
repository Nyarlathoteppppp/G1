#!/bin/bash
# live.sh NAME MODE SECONDS DEG CM MS: real processes (control, mapping) and the simulated robot with a displaced camera; asks for the status every 10 s
cd /tmp/claude-0/s/952302915169/scratchpad/wt_monitor
D=$PWD/live_$1; rm -rf $D; mkdir -p $D
export OMP_NUM_THREADS=1 PYTHONPATH=/home/user/wt/monitor PYTHONSAFEPATH=1
PY=/home/user/venvs/rt/bin/python; uptime > $D/load.txt
$PY -m realtime.runtime.app run --camera forward --camera-size 320 240 --duration $(( $3 + 25 )) --prefix wtm_ --log $D --camera-monitor $2 > $D/out.txt 2>&1 &
APP=$!
sleep 3
$PY robot_moved.py wtm_ $3 $4 $5 $6 > $D/robot.txt 2>&1 &
ROBOT=$!
while kill -0 $ROBOT 2>/dev/null; do sleep 10; $PY -m realtime.runtime.app status --prefix wtm_ >> $D/status.txt 2>&1; echo "---" >> $D/status.txt; done
kill -TERM $APP; wait $APP
uptime >> $D/load.txt
