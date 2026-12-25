#!/bin/bash
# Full test suite in two lanes, one result file per group. Usage: lanes.sh OUTDIR [ROOT]
out=$1; root=${2:-/home/user/G1}; mkdir -p "$out"; cd "$root" || exit 1
export G1_DDS_PYTHON=/home/user/venvs/g1_adapter/bin/python OMP_NUM_THREADS=1
run() { n=$1; shift; [ $# -gt 0 ] || return 0; f=(); for t in "$@"; do f+=("realtime/tests/$t.py"); done
  timeout 900 /home/user/venvs/rt/bin/python -m pytest -q --no-header -p no:cacheprovider "${f[@]}" > "$out/$n.txt" 2>&1; echo "$n exit $? $(tail -n 1 "$out/$n.txt")" >> "$out/summary.txt"; }
: > "$out/summary.txt"
( run stored test_stored_maps; run runtime test_runtime; run cam test_near_field test_people test_camera; run lio test_lio; run rest $(cd realtime/tests && ls test_*.py | sed 's/\.py$//' | grep -v -x -e test_stored_maps -e test_operator -e test_search -e test_runtime -e test_near_field -e test_people -e test_camera -e test_visualization -e test_semantic_memory -e test_calibration -e test_safety_and_planner -e test_lingbot_local -e test_lio -e test_g1_adapter) ) &
( run operator test_operator; run vis test_visualization test_semantic_memory test_calibration; run nav test_safety_and_planner test_lingbot_local; run adapter test_g1_adapter; run search test_search ) &
wait; echo done >> "$out/summary.txt"
