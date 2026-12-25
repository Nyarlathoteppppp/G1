#!/bin/bash
# sequence of lock-step runs, one after the other
S=/tmp/claude-0/s/952302915169/scratchpad; P=$S/review2/cam
while pgrep -f "real_monitor.py .*alphasense" > /dev/null; do sleep 2; done
run() { echo "### $*"; bash $S/wt_run.sh /home/user/wt/r_cam $P/sim_adopt.py "$@"; }
run corridor --seed 2 --seconds 110 --tour 15,0 --tour 0,0 --tour 15,0 --error 0.8:0:0 --error 0:0:12
run crossing --seed 1 --seconds 110 --tour 10,0 --tour 5,3.6 --tour 0,0 --tour 5,-3.6 --tour 10,0 --error 0.8:0:0
run office --seed 3 --seconds 110 --camera factory --tour 11.3,2.4 --tour 10.8,-2.4 --tour 5.5,-2.1 --tour 0,0 --error 0.8:0:0
run office --seed 4 --seconds 110 --camera forward --readout 0.03 --tour 11.3,2.4 --tour 10.8,-2.4 --tour 5.5,-2.1 --tour 0,0
echo finished
