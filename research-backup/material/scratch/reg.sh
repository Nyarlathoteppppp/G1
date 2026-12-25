#!/bin/bash
S=/tmp/claude-0/s/952302915169/scratchpad; export OMP_NUM_THREADS=1; echo -8 > /proc/self/autogroup 2>/dev/null
for m in 2024-11-11-16-14-23 2024-11-18-17-13-09 2024-11-02-21-12-51; do
  timeout 400 /home/user/venvs/rt/bin/python -I -c "import sys; sys.path.insert(0,'/home/user/G1'); sys.argv=['x','/home/user/data/grandtour/$m']; from realtime.benchmarks.lio_grandtour import main; main()" > $S/regc_$m.txt 2>&1 &
done; wait
