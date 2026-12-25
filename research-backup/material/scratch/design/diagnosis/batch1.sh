#!/bin/bash
D=/tmp/claude-0/s/952302915169/scratchpad/design/diagnosis; cd $D
for v in "n.blind_person_speed:0" "w_dynamic_hit:16" "w_dynamic_hit:30" "person_gap:0.25" "dynamic_horizon:6" "w_backward:0.1,w_lateral:0.2" "w_dynamic:5" "w_dynamic:5,w_dynamic_hit:16,w_backward:0.1,w_lateral:0.2"; do
  ./run.sh $D/w0 $D/replay.py --seeds 4 --before 2.9,2.3 --after 6 --set "$v"
done
