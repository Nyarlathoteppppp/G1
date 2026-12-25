#!/bin/bash
# real.sh TAG PORT VIEWER SECONDS [app args]: the released LingBot planner on this processor behind an address
O=/tmp/claude-0/s/952302915169/scratchpad; tag=$1; port=$2; web=$3; wait=$4; shift 4
export PYTHONPATH=/home/user/G1 PYTHONSAFEPATH=1; cd $O/pm
echo -6 > /proc/self/autogroup 2>/dev/null
/home/user/venvs/lingbot_local/bin/python -m realtime.vision.remote realtime.vision.lingbot_local:PlannerModel --threads 3 \
  --args '{"backend": {"kind": "exported", "directory": "/home/user/work/lingbot_local/onnx", "threads": 3}}' --port $port > host_$tag.txt 2>&1 &
host=$!
setsid bash $O/live.sh $tag --path-model tcp://127.0.0.1:$port --viewer --port $web "$@" &
run=$!
node $O/pm/shot.js $web $wait $O/pm/$tag.png
wait $run; kill $host; wait $host
cat $O/pm/host_$tag.txt | tail -n 5
python3 -I - $tag <<'P'
import json, sys
for f in ("mapping","control"):
    d=json.load(open(f"/tmp/claude-0/s/952302915169/scratchpad/live_{sys.argv[1]}/{f}.json"))
    print(f, json.dumps(d["status"].get("path_model"), ensure_ascii=False), d["events"])
P
grep -o '"events".*' $O/live_$tag/out.txt | head -3 | cut -c1-500
