#!/bin/bash
# proc.sh NAME MODE SECONDS [size]: real processes with the simulated robot of the repository
cd /tmp/claude-0/s/952302915169/scratchpad/wt_monitor
D=$PWD/proc_$1; mkdir -p $D
export OMP_NUM_THREADS=1 PYTHONPATH=/home/user/wt/monitor PYTHONSAFEPATH=1
uptime > $D/load.txt
/home/user/venvs/rt/bin/python -m realtime.runtime.app run --sim office --seed 3 --camera forward --duration $3 --prefix wtm_ --log $D --camera-monitor $2 > $D/out.txt 2>&1
uptime >> $D/load.txt
/home/user/venvs/rt/bin/python - $D <<'PY'
import json, sys
d = sys.argv[1]; m = json.load(open(d + "/mapping.json")); s = m["stages_ms"]
print(d.split("/")[-1], {k: (v["n"], v["p50"], v["p95"], v["p99"], v["max"]) for k, v in s.items() if k in ("scan_to_map", "map_insert", "color_fusion", "camera_monitor")}, m["events"], m["status"].get("cameras"))
PY
