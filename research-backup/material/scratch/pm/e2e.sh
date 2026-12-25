#!/bin/bash
# e2e.sh TAG PORT VIEWER SECONDS [app args]: host with the stand-in model, the real processes, a picture of the page
O=/tmp/claude-0/s/952302915169/scratchpad; tag=$1; port=$2; web=$3; wait=$4; shift 4
export PYTHONPATH=/home/user/G1 PYTHONSAFEPATH=1 OMP_NUM_THREADS=1
cd $O/pm; /home/user/venvs/rt/bin/python -m realtime.vision.remote realtime.vision.lingbot_local:route_model --args '{"delay": 0.3}' --port $port > host_$tag.txt 2>&1 &
host=$!
bash $O/live.sh $tag --path-model tcp://127.0.0.1:$port --viewer --port $web "$@" &
run=$!
node $O/pm/shot.js $web $wait $O/pm/$tag.png
wait $run; kill $host; wait $host
grep -v "^$" $O/live_$tag/out.txt | tail -n 12; cat $O/pm/host_$tag.txt | tail -n 5
