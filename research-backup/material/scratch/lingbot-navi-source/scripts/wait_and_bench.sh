#!/bin/bash
# waits for a quiet machine (1-min load < 2) then runs short timing jobs; gives up after 25 min
cd /tmp/claude-0/s/952302915169/scratchpad/lingbot-navi-source
for i in $(seq 1 100); do
  l=$(cut -d' ' -f1 /proc/loadavg); m=$(awk '/MemAvailable/{print int($2/1e6)}' /proc/meminfo)
  if awk "BEGIN{exit !($l < 2.0 && $m > 6)}"; then
    echo "start load=$l mem=$m $(date +%T)"
    timeout 100 venv/bin/python -I scripts/micro.py hf/header.json
    timeout 120 venv/bin/python -I scripts/cpu_bench.py hf/header.json vit
    timeout 280 venv/bin/python -I scripts/cpu_bench.py hf/header.json text 1000,4000 1 --bf16-store
    echo "end $(cat /proc/loadavg) $(date +%T)"; exit 0
  fi
  sleep 15
done
echo "never quiet"
