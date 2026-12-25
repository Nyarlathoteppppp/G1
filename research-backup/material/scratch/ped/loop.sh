#!/bin/bash
# loop.sh ROOT TAG SCENE FIRST RUNS JOBS [more]: batch of the full simulation in the background, one result line per run
O=/tmp/claude-0/s/952302915169/scratchpad; R=$1 T=$2 S=$3 F=$4 N=$5 J=$6; shift 6
(setsid nohup bash $O/wt_run.sh $R realtime.benchmarks.closed_loop_batch $S --runs $N --first $F --jobs $J "$@" > $O/ped/full/${T}_${S}_$F.txt 2>&1 &)
