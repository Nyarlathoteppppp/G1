#!/bin/bash
# Full test suite in three lanes, one result file per group. Usage: lanes3.sh OUTDIR ROOT
out=$1; root=$2; mkdir -p "$out"; cd "$root" || exit 1
export LINGBOT_NAVI_SOURCE=/home/user/robbyant/lingbot-navi G1_DESCRIPTION=/home/user/ref/unitreerobotics/unitree_ros/robots/g1_description G1_DDS_PYTHON=/home/user/venvs/g1_adapter/bin/python OMP_NUM_THREADS=1 PYTHONPATH=$root PYTHONSAFEPATH=1
run() { n=$1; shift; f=(); for t in "$@"; do f+=("realtime/tests/$t.py"); done
  timeout 1200 /home/user/venvs/rt/bin/python -m pytest -q --no-header -p no:cacheprovider --durations=5 "${f[@]}" > "$out/$n.txt" 2>&1; echo "$n exit $? $(tail -n 1 "$out/$n.txt")" >> "$out/summary.txt"; }
: > "$out/summary.txt"
( run stored test_stored_maps; run runtime test_runtime; run lio test_lio; run faults test_faults ) &
( run operator test_operator; run vis test_visualization test_semantic_memory test_calibration; run adapter test_g1_adapter ) &
( run search test_search; run cam test_near_field test_people test_camera test_camera_monitor; run models test_remote_model test_path_model; run nav test_safety_and_planner test_lingbot_local test_benchmarks ) &
( run nogo test_no_go ) &
wait; ls realtime/tests/test_*.py | wc -l >> "$out/summary.txt"; echo done >> "$out/summary.txt"
