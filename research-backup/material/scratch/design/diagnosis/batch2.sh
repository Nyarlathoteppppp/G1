#!/bin/bash
# variants of the prototype on the replays, one process at a time
D=/tmp/claude-0/s/952302915169/scratchpad/design/diagnosis; cd $D
for v in "people_model:1,w_dynamic:0" "people_model:2,w_dynamic:0" "people_model:2,w_dynamic:0,gain_vy:0.77,gain_back:0.9" "people_model:2,w_dynamic:0,gain_vy:0.77,gain_back:0.9,p_turn:0,p_turn_blocked:0"; do
  ./run.sh $D/w1 $D/replay.py --seeds 4 --before 2.9,2.3 --after 6 --set "$v"
done
