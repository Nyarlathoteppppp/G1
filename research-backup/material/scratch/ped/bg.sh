#!/bin/bash
# bg.sh LOG args of variants.py: runs in the background
O=/tmp/claude-0/s/952302915169/scratchpad; L=$1; shift
(setsid nohup bash $O/wt_run.sh /home/user/G1 $O/ped/variants.py "$@" > $L 2>&1 &)
