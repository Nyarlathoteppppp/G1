#!/bin/bash
# Latency and numerical deviation of all backends, one after the other.
W=/home/user/work/lingbot_local; cd /home/user/G1
export LINGBOT_NAVI_WEIGHTS=$W/weights LINGBOT_NAVI_SOURCE=/home/user/robbyant/lingbot-navi OMP_NUM_THREADS=1
P="nice -n 0 /home/user/venvs/lingbot_local/bin/python -I"
while pgrep -f "lingbot_local (openloop|sim)" >/dev/null; do sleep 5; done
[ -f $W/onnx/vision_640x480_int8.onnx ] || $P $W/tools/q.py > $W/q.log 2>&1
run() { # backend threads count extra
  $P -m realtime.benchmarks.lingbot_local latency /home/user/data/grandtour/2024-11-11-16-14-23 --scene $W/scene.npz --onnx $W/onnx --backend $1 --threads $2 --count $3 --warmup 4 --stride 4 --start 600 "${@:4}" 2>>$W/lat.err | grep backend >> $W/latency.jsonl
}
[ -f $W/ref.npz ] || run torch:bf16 1 24 --save $W/ref.npz
for b in openvino:bf16 openvino:f32 onnx:int8 torch:fp32 onnx:fp32 torch:int8; do run $b 1 24 --reference $W/ref.npz; done
for t in 2 4; do for b in openvino:bf16 torch:bf16 onnx:int8 torch:fp32 onnx:fp32; do run $b $t 14 --reference $W/ref.npz; done; done
echo done >> $W/latency.jsonl
