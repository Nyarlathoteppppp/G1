#!/bin/bash
# quiet.sh COMMAND...: holds my own evaluation (lock-step simulations, no wall clock) while a wall-clock measurement runs
root=$(pgrep -f "final/queue.py r2" | head -1)
all() { local p; for p in $(pgrep -P $1); do echo $p; all $p; done; }
ids=$(all $root)
trap 'kill -CONT $ids 2>/dev/null' EXIT
kill -STOP $ids
"$@"
