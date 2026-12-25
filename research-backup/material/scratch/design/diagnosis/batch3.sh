#!/bin/bash
D=/tmp/claude-0/s/952302915169/scratchpad/design/diagnosis; cd $D
B="people_model:2,w_dynamic:0,gain_vy:0.77,gain_back:0.9"
for v in "$B" "$B,n.keep_people:0.8" "$B,n.keep_people:0.8,n.no_sway:1" "$B,n.keep_people:0.8,n.no_sway:1,w_tail:0.5" "$B,n.keep_people:0.8,n.no_sway:1,w_change:0.3"; do
  ./run.sh $D/w2 $D/replay.py --seeds 4 --before 2.9,2.3 --after 6 --set "$v"
done
