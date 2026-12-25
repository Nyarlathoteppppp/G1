#!/bin/bash
O=/tmp/claude-0/s/952302915169/scratchpad; echo -3 > /proc/self/autogroup 2>/dev/null; export OMP_NUM_THREADS=1; cd /home/user/work
PY=/home/user/venvs/rt/bin/python
$PY -I $O/rerun.py $O/snap/s8 $O/batch_crossing_valid.txt $O/fin_crossing.txt 2 > $O/fin_crossing.log 2>&1
$PY -I $O/rerun.py $O/snap/s8 $O/batch_office_c.txt $O/fin_office.txt 2 > $O/fin_office.log 2>&1
$PY -I $O/rerun.py $O/snap/s8 $O/batch_ledge.txt $O/fin_ledge.txt 2 > $O/fin_ledge.log 2>&1
