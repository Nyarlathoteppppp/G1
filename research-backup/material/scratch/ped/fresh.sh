# fresh.sh OUT SCENE FIRST BLOCK BLOCKS TAG:SNAP[:SPEC]...: full simulation on new starts, BLOCK runs of every version in turn, so that the versions can be compared at any time
O=/tmp/claude-0/s/952302915169/scratchpad; OUT=$1 S=$2 F=$3 B=$4 N=$5; shift 5; mkdir -p $OUT
for ((i=0; i<N; i++)); do for a in "$@"; do
  IFS=: read -r tag snap spec <<< "$a"; f=$((F+i*B)); done_=$OUT/$tag.$S.$f.ok; [ -e $done_ ] && continue
  while [ -e $OUT/pause ]; do sleep 2; done
  export G1RT_LOCAL="$spec"
  bash $O/wt_run.sh $O/snap/$snap realtime.benchmarks.closed_loop_batch $S --runs $B --first $f --jobs 4 --max-time 120 > $OUT/$tag.$S.$f.txt 2>&1 && touch $done_
done; done
echo done > $OUT/$S.$F.done
