#!/bin/bash
# stopq.sh: stops my planar batches (queue.sh and variants.py) with their workers
for p in $(pgrep -f "[q]ueue2*.sh /tmp/claude-0") $(pgrep -f "[v]ariants.py") $(pgrep -f "[t]odo.py"); do g=$(ps -o pgid= -p $p | tr -d ' '); [ -n "$g" ] && kill -TERM -- -$g 2>/dev/null; done; sleep 1; pgrep -fc "[v]ariants.py"; true
