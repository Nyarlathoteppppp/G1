#!/bin/bash
D=/tmp/claude-0/s/952302915169/scratchpad/design/diagnosis; cd $D
P="people_model:2,w_dynamic:0,gain_vy:0.77,gain_back:0.9,n.keep_people:0.8"
./run.sh $D/w0 $D/stress.py turn 40 0 --warning 1.2,2.2 --name "baseline"
for v in "p_turn:0.15" "p_turn:0.3" "w_people:60,p_turn:0.05" "w_people:60,p_turn:0.15"; do ./run.sh $D/w2 $D/stress.py turn 40 0 --warning 1.2,2.2 --set "$P,$v" --name "$v"; done
