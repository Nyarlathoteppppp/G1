#!/bin/bash
# run_sim.sh <tag> <scene> <seed> [extra args]: one closed-loop run in the background-friendly form
S=/tmp/claude-0/s/952302915169/scratchpad; tag=$1; scene=$2; seed=$3; shift 3
echo -8 > /proc/self/autogroup 2>/dev/null
export OMP_NUM_THREADS=1
args=$(printf "'%s'," "$scene" --seed "$seed" --quiet --save "$S/${tag}_${scene}_${seed}.npz" "$@")
timeout 500 /home/user/venvs/rt/bin/python -I -c "import sys; sys.path.insert(0,'/home/user/G1'); sys.argv=['closed_loop',$args]; from realtime.simulation.closed_loop import main; main()" > "$S/${tag}_${scene}_${seed}.txt" 2>&1
echo "exit $?" >> "$S/${tag}_${scene}_${seed}.txt"
