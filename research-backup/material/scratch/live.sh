#!/bin/bash
# live.sh <tag> [app run args]: one run with real processes and a simulated robot
S=/tmp/claude-0/s/952302915169/scratchpad; tag=$1; shift
echo -8 > /proc/self/autogroup 2>/dev/null
export OMP_NUM_THREADS=1; mkdir -p $S/live_$tag
args=$(printf "'%s'," run --log "$S/live_$tag" --prefix "t${tag}_" "$@")
timeout -s INT 150 /home/user/venvs/rt/bin/python -I -c "import sys; sys.path.insert(0,'/home/user/G1'); sys.argv=['app',$args]; from realtime.runtime.app import main; sys.exit(main())" > $S/live_$tag/out.txt 2>&1
echo "exit $?" >> $S/live_$tag/out.txt
