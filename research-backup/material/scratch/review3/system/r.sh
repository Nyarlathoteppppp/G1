#!/bin/bash
# r.sh SCRIPT [args]
S=/tmp/claude-0/s/952302915169/scratchpad; exec nice -n 10 bash $S/wt_run.sh $S/review3/system/wt $S/review3/system/$1 "${@:2}"
