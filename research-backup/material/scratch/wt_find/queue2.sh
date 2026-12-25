#!/bin/bash
# baseline of the closed loop with the unmodified code, one simulation at a time
D=/tmp/claude-0/s/952302915169/scratchpad/wt_find
for s in 0 1 2; do bash $D/../wt_run.sh $D/base realtime.simulation.closed_loop office --seed $s > $D/b_office$s.txt 2>&1; done
touch $D/queue2.done
