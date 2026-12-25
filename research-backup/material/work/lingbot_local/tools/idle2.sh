#!/bin/bash
W=/home/user/work/lingbot_local; cd /home/user/G1
export LINGBOT_NAVI_WEIGHTS=$W/weights LINGBOT_NAVI_SOURCE=/home/user/robbyant/lingbot-navi OMP_NUM_THREADS=1
run() { /home/user/venvs/lingbot_local/bin/python -I -m realtime.benchmarks.lingbot_local latency /home/user/data/grandtour/2024-11-11-16-14-23 --scene $W/scene.npz --onnx $W/onnx --backend $1 --threads $2 --count $3 --warmup 9 --stride 4 --start 600 --reference $W/ref.npz 2>>$W/lat.err | grep backend >> $W/latency_idle2.jsonl; }
run torch:bf16 4 40; run torch:bf16 2 34; run onnx:int8 2 34; run onnx:int8 4 34; run torch:bf16 1 24
echo done >> $W/latency_idle2.jsonl
