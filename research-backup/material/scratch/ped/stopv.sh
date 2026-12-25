#!/bin/bash
# stopv.sh: stops the batches started from variants.py (mine), with their workers
for p in $(pgrep -f "[v]ariants.py"); do g=$(ps -o pgid= -p $p | tr -d ' '); [ -n "$g" ] && kill -TERM -- -$g 2>/dev/null; done; sleep 1; pgrep -fc "[v]ariants.py"
