#!/bin/bash
# After the timing pass: FP16 graph check, the real model inside the worker, and the comparison test with the released planner.
W=/home/user/work/lingbot_local; cd /home/user/G1
export LINGBOT_NAVI_WEIGHTS=$W/weights LINGBOT_NAVI_SOURCE=/home/user/robbyant/lingbot-navi OMP_NUM_THREADS=1
while pgrep -f "tools/(quiet|sims).sh" >/dev/null; do sleep 3; done
/home/user/venvs/lingbot_local/bin/python -I -m pytest -q -p no:cacheprovider realtime/tests/test_lingbot_local.py -k released > $W/released.log 2>&1
sed -i 's/end=time.time()+90/end=time.time()+300/' $W/tools/wk.py
/home/user/venvs/rt/bin/python -I $W/tools/wk.py > $W/wk.log 2>&1
/home/user/venvs/lingbot_local/bin/python -I -m realtime.vision.export_onnx --weights $W/weights --source $LINGBOT_NAVI_SOURCE --out $W/onnx --fp16 --check --threads 1 > $W/export16.log 2>&1
echo done > $W/final.done
