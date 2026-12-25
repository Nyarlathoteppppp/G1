#!/bin/bash
D=/tmp/claude-0/s/952302915169/scratchpad/design/diagnosis; cd $D
while pgrep -f "batch6.sh" > /dev/null; do sleep 2; done
./mk.sh w4 2>&1 | grep -v lto
P="people_model:2,w_dynamic:0,gain_vy:0.77,gain_back:0.9,n.keep_people:0.8"
./run.sh $D/w3 $D/stress.py turn 40 0 --warning 1.2,2.2 --name "engineer 12:43"
for v in "p_turn:0.15,p_turn_blocked:0.3,n.keep_people:0.8" "p_turn:0.3,p_turn_blocked:0.3,n.keep_people:0.8"; do ./run.sh $D/w4 $D/stress.py turn 40 0 --warning 1.2,2.2 --set "$v" --name "engineer + turn case: $v"; done
./run.sh $D/w2 $D/stress.py turn 40 0 --warning 1.2,2.2 --set "$P,p_turn:0.3,commit_time:0.84" --name "prototype p_turn:0.3,commit_time:0.84"
