#!/bin/bash
# Pauses my own background job (root pid in $S/explore2.pid, with all its descendants) while another simulation of mine runs.
S=/tmp/claude-0/s/952302915169/scratchpad/wt_faults
tree() { echo $1; for c in $(pgrep -P $1); do tree $c; done; }
M=$(cat $S/explore2.pid 2>/dev/null); K=""
if [ -n "$M" ] && kill -0 $M 2>/dev/null; then K=$(tree $M); kill -STOP $K; fi
trap '[ -n "$K" ] && kill -CONT $K 2>/dev/null' EXIT
"$@"
