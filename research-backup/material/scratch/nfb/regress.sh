#!/bin/bash
O=/tmp/claude-0/s/952302915169/scratchpad
for s in office crossing; do bash $O/snap.sh nf2 $O/nfb/batch_$s.log realtime.benchmarks.closed_loop_batch $s --runs 8 --jobs 1 --depth; done
for s in corridor ledge; do bash $O/snap.sh nf2 $O/nfb/batch_$s.log realtime.benchmarks.closed_loop_batch $s --runs 4 --jobs 1 --depth; done
