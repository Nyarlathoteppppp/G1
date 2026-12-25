#!/bin/bash
S=/tmp/claude-0/s/952302915169/scratchpad; P=$S/review2/cam
while pgrep -f "review2/cam/faults.sh" > /dev/null; do sleep 2; done
cd /home/user/wt/r_cam; export PYTHONPATH=. PYTHONSAFEPATH=1 OMP_NUM_THREADS=1
timeout 400 /home/user/venvs/rt/bin/python -m realtime.runtime.app run --sim office --camera forward --camera-monitor adopt --prefix rcam_ --detector color --find extinguisher --depth \
  --autosave $P/auto5 --autosave-period 8 --viewer --port 8799 --inject kill:mapping:25 --inject kill:control:60 --duration 170 --log $P/run5
echo finished
