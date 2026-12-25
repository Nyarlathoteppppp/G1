#!/bin/bash
# waits until the parts that are running have finished, then goes on with the short list
O=/tmp/claude-0/s/952302915169/scratchpad/final; q=$1
while [ -n "$(pgrep -P $q)" ]; do sleep 3; done
sleep 3; kill $q
export ONLY="loop_ledge_0 loop_corridor_0 find_0 find_1 find_2 fault_office_0 fault_crossing_0 depth_office_0 depth_crossing_0 depth_ledge_0 depth_corridor_0 alike_0 model_crossing_0 model_office_0"
exec python3 -I $O/queue2.py r1 100 3 >> $O/r1.log 2>&1
