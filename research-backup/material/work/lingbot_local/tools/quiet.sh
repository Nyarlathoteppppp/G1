#!/bin/bash
# Second pass: fewer steps, waits a while for a calmer machine before every run.
W=/home/user/work/lingbot_local; cd /home/user/G1
export LINGBOT_NAVI_WEIGHTS=$W/weights LINGBOT_NAVI_SOURCE=/home/user/robbyant/lingbot-navi OMP_NUM_THREADS=1
run() {
  for i in $(seq 1 ${WAIT:-20}); do awk '{exit !($1<2.0)}' /proc/loadavg && break; sleep 6; done
  /home/user/venvs/lingbot_local/bin/python -I -m realtime.benchmarks.lingbot_local latency /home/user/data/grandtour/2024-11-11-16-14-23 --scene $W/scene.npz --onnx $W/onnx --backend $1 --threads $2 --count 24 --warmup 9 --stride 4 --start 600 --reference $W/ref.npz 2>>$W/lat.err | grep backend >> $W/latency3.jsonl
}
for x in openvino:bf16,1 torch:bf16,1 onnx:fp32,1 torch:int8,1 openvino:f32,2; do run ${x%,*} ${x#*,}; done
echo done
