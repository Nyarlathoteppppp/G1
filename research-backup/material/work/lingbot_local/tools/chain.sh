#!/bin/bash
W=/home/user/work/lingbot_local; cd /home/user/G1
export LINGBOT_NAVI_WEIGHTS=$W/weights LINGBOT_NAVI_SOURCE=/home/user/robbyant/lingbot-navi OMP_NUM_THREADS=1
while pgrep -f "lingbot_local openloop" >/dev/null; do sleep 3; done
/home/user/venvs/lingbot_local/bin/python -I -m realtime.benchmarks.lingbot_local openloop /home/user/data/grandtour/2024-11-11-16-14-23 --scene $W/scene.npz --cache $W/feat --backend openvino:bf16 --onnx $W/onnx --threads 1 --windows 60 --count 26 --evaluate 1 --camera-height 0.72 --age-scale 0.2 --offsets 0 0.5 -0.5 --save $W/openloop_age.npz > $W/openloop_age.log 2>&1
exec $W/tools/queue.sh
