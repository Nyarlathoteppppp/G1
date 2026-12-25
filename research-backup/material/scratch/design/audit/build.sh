#!/bin/bash
# builds my own copy, one compiler at a time; stops after 100 s and can be called again
cd /tmp/claude-0/s/952302915169/scratchpad/design/audit/snapfix
B=/tmp/claude-0/s/952302915169/scratchpad/design/audit/buildfix
[ -f $B/CMakeCache.txt ] || cmake -S realtime/cpp -B $B -DPython_EXECUTABLE=/home/user/venvs/rt/bin/python -DCMAKE_BUILD_TYPE=Release > $B.log 2>&1
timeout 110 cmake --build $B --parallel 1 2>&1 | tail -3
