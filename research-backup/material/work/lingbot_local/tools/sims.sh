#!/bin/bash
# All runs use one snapshot of the code, other people are editing the tree.
W=/home/user/work/lingbot_local; S=$W/snap; rm -rf $S; mkdir -p $S; cp -r /home/user/G1/realtime $S/; cd $S
export LINGBOT_NAVI_WEIGHTS=$W/weights LINGBOT_NAVI_SOURCE=/home/user/robbyant/lingbot-navi OMP_NUM_THREADS=1
nice -n 5 /home/user/venvs/rt/bin/python -I -c "import sys; sys.path.insert(0,'$S'); exec(open('$W/tools/oracle.py').read())" > $W/oracle.log 2>&1 &
P() { nice -n 5 /home/user/venvs/lingbot_local/bin/python -I -c "import sys; sys.path.insert(0,'$S'); from realtime.benchmarks.lingbot_local import main; main()" sim office --max-time 60 "$@"; }
for s in 0 1 2; do
P --seed $s --backend none > $W/sim2_none_$s.log 2>&1
P --seed $s --backend openvino:bf16 --onnx $W/onnx --threads 1 --latency draw --save $W/sim2_apply_$s.npz > $W/sim2_apply_$s.log 2>&1
done
