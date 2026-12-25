# abq.sh SCENE FIRST RUNS TAG=SPEC...: full simulation with other settings of the local planner, one after the other
O=/tmp/claude-0/s/952302915169/scratchpad; S=$1 F=$2 N=$3; shift 3
while pgrep -f "[c]losed_loop_batch" >/dev/null; do sleep 1; done
for a in "$@"; do export G1RT_LOCAL="${a#*=}"; bash $O/wt_run.sh $O/snap/turn8e realtime.benchmarks.closed_loop_batch $S --runs $N --first $F --jobs 4 --max-time 120 > $O/ped/full/${a%%=*}_${S}_$F.txt 2>&1; done
echo done >> $O/ped/full/abq.done
