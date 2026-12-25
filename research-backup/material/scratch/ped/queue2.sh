#!/bin/bash
# queue2.sh ROOT OUTDIR JOBS FIRST RUNS "SCENE NAME[=spec]..." ...: missing runs of the planar bench, one scene after the other
O=/tmp/claude-0/s/952302915169/scratchpad; R=$1 D=$2 J=$3 F=$4 N=$5; shift 5; mkdir -p $D
for job in "$@"; do set -- $job; S=$1; shift; bash $O/wt_run.sh $R $O/ped/todo.py $D $S $F $N $J "$@" >> $D/log.txt 2>&1; done
