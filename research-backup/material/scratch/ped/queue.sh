#!/bin/bash
# queue.sh ROOT OUTDIR JOBS FIRST RUNS "SCENE NAME[=spec]..." ...: batches of the planar bench, one after the other, in the background
O=/tmp/claude-0/s/952302915169/scratchpad; R=$1 D=$2 J=$3 F=$4 N=$5; shift 5; mkdir -p $D
for job in "$@"; do set -- $job; S=$1; shift; bash $O/wt_run.sh $R $O/ped/variants.py $S $N $F $J $D "$@" >> $D/$S.txt 2>&1; done
