#!/bin/bash
# waits for batch3, then separates the parts of the tracker (unchanged planner)
D=/tmp/claude-0/s/952302915169/scratchpad/design/diagnosis; cd $D
while pgrep -f "diagnosis/batch3.sh" > /dev/null || pgrep -f "bash ./batch3.sh" > /dev/null; do sleep 2; done
for e in small_sigma true_v both; do ./run.sh $D/w0 $D/replay.py --seeds 4 --before 2.9,2.3 --after 6 --eyes $e; done
