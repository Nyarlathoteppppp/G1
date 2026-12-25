#!/bin/bash
S=/tmp/claude-0/s/952302915169/scratchpad; P=$S/review2/cam
while pgrep -f "review2/cam/next.sh" > /dev/null; do sleep 2; done
D=/home/user/data/hr2kilo
bash $S/wt_run.sh /home/user/wt/r_cam $P/g1_sigma.py $D/run.bag
bash $S/wt_run.sh /home/user/wt/r_cam $P/g1_sigma.py $D/short_corridor.bag
bash $S/wt_run.sh /home/user/wt/r_cam $P/g1_sigma.py $D/long_corridor.bag 200 420
echo "### unchanged program, exact calibration"; bash $S/wt_run.sh /home/user/wt/r_cam realtime.simulation.closed_loop corridor --seed 1 --quiet --camera forward --camera-monitor adopt --max-time 110 --tour 2 0 --tour 10 0 --tour 2 0 --tour 10 0 --tour 2 0 --tour 10 0
echo finished
