#!/bin/bash
# the final runs once more, now with the watch on the last turn; then moved 7 and 8 a second time; then the ablation of the viewing places
D=/tmp/claude-0/s/952302915169/scratchpad/wt_find
S=$D/snap5; rm -rf $S $D/final5; mkdir -p $S $D/final5; cp -r /home/user/wt/find/realtime $S/
A=$D/snapC; rm -rf $A; mkdir -p $A; cp -r $S/realtime $A/; cp $D/base/realtime/semantic_memory/coverage.py $A/realtime/semantic_memory/
while [ ! -e $D/queue6.done ]; do sleep 5; done
bench() { bash $D/../wt_run.sh $S realtime.benchmarks.find_object --jobs 1 --tmp $D/final5 --log $D/final5.jsonl "$@" >> $D/final5.txt 2>&1; }
bench --runs 1 --first 9 --task new
for s in 7 8; do bench --runs 1 --first $s --task new --task again --task moved; done
bench --runs 1 --first 0 --task new
bench --runs 1 --first 2 --task new
bench --runs 1 --first 5 --task fresh
for s in 0 1 2; do bash $D/../wt_run.sh $S realtime.simulation.closed_loop office --seed $s > $D/g_office$s.txt 2>&1; done
touch $D/queue8a.done
for s in 7 8; do bash $D/../wt_run.sh $S realtime.benchmarks.find_object --jobs 1 --tmp $D/final5 --log $D/repeat5.jsonl --runs 1 --first $s --task moved >> $D/repeat5.txt 2>&1; done
bash $D/../wt_run.sh $A $D/rec.py new 9 --log $D/ablationC.jsonl --out $D/ablC_new9.pkl --t0 40 --t1 240 --maps $D/mapsC > $D/ablC_new9.txt 2>&1
touch $D/queue8.done
