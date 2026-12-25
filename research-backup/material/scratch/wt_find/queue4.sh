#!/bin/bash
# final runs with the committed code, one simulation at a time
D=/tmp/claude-0/s/952302915169/scratchpad/wt_find
S=$D/snap4; rm -rf $S; mkdir -p $S $D/final; cp -r /home/user/wt/find/realtime $S/
bench() { bash $D/../wt_run.sh $S realtime.benchmarks.find_object --jobs 1 --tmp $D/final --log $D/final.jsonl "$@" >> $D/final.txt 2>&1; }
bench --runs 1 --first 9 --task new
for s in 7 8; do bench --runs 1 --first $s --task new --task again --task moved; done
bench --runs 1 --first 0 --task new
bench --runs 1 --first 2 --task new
bench --runs 1 --first 5 --task fresh
for s in 0 1 2; do bash $D/../wt_run.sh $S realtime.simulation.closed_loop office --seed $s > $D/f_office$s.txt 2>&1; done
touch $D/queue4.done
