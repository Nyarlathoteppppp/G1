#!/bin/bash
# all simulation runs of the benchmark, one after the other; finished ones are skipped
cd /tmp/claude-0/s/952302915169/scratchpad/wt_monitor
run() { name=$1; shift; grep -q '"case"' sim_$name.log 2>/dev/null || bash ../wt_run.sh /home/user/wt/monitor realtime.benchmarks.camera_monitor "$@" --out $PWD/runs.jsonl --progress > sim_$name.log 2>&1; }
run factory5 office --seed 5 --camera factory --error 1:2:15
run knock4 office --seed 4 --knock 1:2:15:60
run knock6f office --seed 6 --camera factory --knock 1:2:15:60
run knock2x crossing --seed 2 --knock 1:2:15:60
run office3 office --seed 3 --error 1:2:15
run crossing1 crossing --seed 1 --error 1:2:15
