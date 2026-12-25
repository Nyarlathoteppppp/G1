#!/bin/bash
D=/tmp/claude-0/s/952302915169/scratchpad/design/diagnosis; cd $D
while pgrep -f "batch[34].sh" > /dev/null; do sleep 2; done
W="w_dynamic:5,w_dynamic_hit:16,w_backward:0.1,w_lateral:0.2"
P="people_model:2,w_dynamic:0,gain_vy:0.77,gain_back:0.9,n.keep_people:0.8"
./run.sh $D/w3 $D/replay.py --seeds 4 --before 2.9,2.3 --after 6 --name "engineer 12:43"
./run.sh $D/w3 $D/stress.py turn 100 0 --name "engineer 12:43"
./run.sh $D/w0 $D/stress.py turn 100 0 --set "$W" --name "weights only"
./run.sh $D/w2 $D/stress.py turn 100 0 --set "$P" --name "prototype p_turn"
./run.sh $D/w2 $D/stress.py turn 100 0 --set "$P,p_turn:0,p_turn_blocked:0" --name "prototype without p_turn"
