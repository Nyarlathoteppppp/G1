#!/bin/bash
O=/tmp/claude-0/s/952302915169/scratchpad; B=realtime.benchmarks.closed_loop_batch
$O/snap.sh s1 $O/batch_crossing.txt $B crossing --runs 24 --jobs 3 --max-time 75 --out $O/batch_x
$O/snap.sh s1 $O/batch_ledge.txt $B ledge --runs 9 --jobs 3 --max-time 75 --out $O/batch_l
