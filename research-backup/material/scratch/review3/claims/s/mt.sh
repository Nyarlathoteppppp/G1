#!/bin/bash
# mt.sh "MUTATION" pytest-args: tests of my copy with a feature switched off
export MUT="$1"; shift; W=${WT:-/tmp/claude-0/s/952302915169/scratchpad/review3/claims/wt}; cd $W
export OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 PYTHONSAFEPATH=1 PYTHONPATH=$W:/tmp/claude-0/s/952302915169/scratchpad/review3/claims/s
exec nice -n 10 /home/user/venvs/rt/bin/python -m pytest -q -p no:cacheprovider -p mut "$@" 2>&1 | grep -E "^FAILED|^ERROR|passed|failed|MUT|Error" | cut -c1-230
