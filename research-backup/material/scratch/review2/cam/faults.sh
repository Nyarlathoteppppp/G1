#!/bin/bash
S=/tmp/claude-0/s/952302915169/scratchpad; P=$S/review2/cam
while pgrep -f "review2/cam/corr2.sh" > /dev/null; do sleep 2; done
timeout 900 bash $S/wt_run.sh /home/user/wt/r_cam realtime.simulation.closed_loop office --seed 7 --quiet --camera forward --camera-monitor adopt --camera-error 1 2 15 0.1 --depth --rearm --max-time 170 \
  --tour 10.8 -2.4 --tour 5.5 -2.1 --tour 0 0 --tour 0.2 2.4 --tour 5 2.9 \
  --fault lidar_loss:22:1.2 --fault map_restart:30:2:6 --fault lost_map:42:3 --fault control_restart:55:1 --fault map_restart:57:3:1 --fault camera_loss:85:4 --fault camera_clock:95:8:0.3 --fault map_restart:120:2:4
echo finished
