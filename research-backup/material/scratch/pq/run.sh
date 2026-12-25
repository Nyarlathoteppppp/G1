#!/bin/bash
O=/tmp/claude-0/s/952302915169/scratchpad; echo 6 > /proc/self/autogroup 2>/dev/null; cd $O/pq; export PYTHONPATH=/home/user/G1 PYTHONSAFEPATH=1
D=/home/user/data/grandtour/2024-11-11-16-14-23/img
/home/user/venvs/lingbot_local/bin/python -m realtime.benchmarks.picture_quality planner $D/hdr_front --model /home/user/work/lingbot_local/onnx --runs ${1:-20} > planner.txt 2>&1
/home/user/venvs/semantic_memory/bin/python -m realtime.benchmarks.picture_quality detector $D/hdr_front --model /home/user/work/detectors/owlv2-b16 --runs ${1:-20} > detector.txt 2>&1
