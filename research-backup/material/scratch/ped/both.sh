#!/bin/bash
# both.sh OUTDIR FIRST RUNS JOBS "ROOT SCENE NAME[=spec]..." ...: every line in its own process, side by side
O=/tmp/claude-0/s/952302915169/scratchpad; D=$1 F=$2 N=$3 J=$4; shift 4; mkdir -p $D
for l in "$@"; do set -- $l; R=$1 S=$2; shift 2; bash $O/wt_run.sh $O/snap/$R $O/ped/todo.py $D $S $F $N $J "$@" >> $D/log.txt 2>&1 & done; wait
