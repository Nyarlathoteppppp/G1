#!/bin/bash
cd /tmp/claude-0/s/952302915169/scratchpad/audit-lidar/src/lidar
for d in -20 -10 -5 5 10 20; do
  uv run --offline --python 3.12 --with-requirements requirements.txt python -B /tmp/claude-0/s/952302915169/scratchpad/audit-lidar/run_traj.py /tmp/claude-0/s/952302915169/scratchpad/audit-lidar/data/gt1114 3.5 0.868 $d /tmp/claude-0/s/952302915169/scratchpad/audit-lidar/out/gt1114_fwd_d$d.npz fwd 2>&1 | tail -1 | sed "s/^/delay $d: /"
done
