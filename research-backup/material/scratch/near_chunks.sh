#!/bin/bash
# real recording in pieces; the result of each piece is a file
O=/tmp/claude-0/s/952302915169/scratchpad; export OMP_NUM_THREADS=1; echo 5 > /proc/self/autogroup
rm -rf $O/snap/near1; mkdir -p $O/snap/near1; cp -r /home/user/G1/realtime $O/snap/near1/
sed "s#/home/user/G1#$O/snap/near1#; s#print(\"  \", \*r, \"| frames\"#print(\"  \", *r, \"| frames\"#" $O/near_map.py > $O/near_map_snap.py
for a in 300 700 1250 1800 2350 2900; do timeout 900 /home/user/venvs/rt/bin/python -I $O/near_map_snap.py depth_camera_front_upper $a $((a+250)) > $O/near/chunk_$a.txt 2>&1; done
for a in 340 1250 2350; do timeout 900 /home/user/venvs/rt/bin/python -I $O/near_map_snap.py depth_camera_front_upper $a $((a+150)) 1.5 -1.2 0.02 > $O/near/inject_$a.txt 2>&1; done
echo done > $O/near/chunks_done
