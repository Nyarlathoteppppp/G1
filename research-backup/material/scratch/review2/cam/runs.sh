#!/bin/bash
# real program, one run after the other, own prefix only
P=/tmp/claude-0/s/952302915169/scratchpad/review2/cam
cd /home/user/wt/r_cam
export PYTHONPATH=. PYTHONSAFEPATH=1 OMP_NUM_THREADS=1
APP="/home/user/venvs/rt/bin/python -m realtime.runtime.app"
rm -rf $P/auto2 $P/map2 $P/auto3 $P/run2 $P/run3 $P/run4
# 2: adopt, autosave, the mapping process is killed twice, the control process once, depth camera, colour detector stand-in
$APP run --sim office --camera forward --prefix rcam_ --duration 70 --camera-monitor adopt --autosave $P/auto2 --autosave-period 8 --save $P/map2 --depth --detector color \
   --inject kill:mapping:18 --inject kill:control:30 --inject kill:mapping:40 --log $P/run2 > $P/run2.txt 2>&1
# 3: goes on with the stored map
$APP run --sim office --seed 5 --camera forward --prefix rcam_ --duration 60 --map $P/map2 --autosave $P/auto3 --autosave-period 8 --inject kill:mapping:25 --log $P/run3 > $P/run3.txt 2>&1
# 4: mapping stopped for a while
$APP run --sim office --seed 6 --camera forward --prefix rcam_ --duration 60 --inject stop:mapping:15:4 --inject stop:mapping:30:1.5 --log $P/run4 > $P/run4.txt 2>&1
echo finished >> $P/run4.txt
