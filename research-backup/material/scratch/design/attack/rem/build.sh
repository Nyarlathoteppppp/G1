#!/bin/bash
# builds _plan5 (my changes to the draft of 12:43) next to the parent directory, one process
cd "$(dirname "$0")"; set -e
F="-O3 -DNDEBUG -std=gnu++17 -fPIC -fvisibility=hidden -fno-math-errno -fno-trapping-math -march=native -fopenmp -Dg1rt=g1rt5 -I. -I/tmp/claude-0/s/952302915169/scratchpad/design/attack/wt/realtime/cpp/include -isystem /usr/include/python3.12 -isystem /home/user/venvs/rt/lib/python3.12/site-packages/pybind11/include -isystem /usr/include/eigen3"
g++ $F -c bind_planner.cpp -o bind.o
g++ $F -c planner.cpp -o planner.o
g++ -shared -fopenmp -o ../_plan5.tmp bind.o planner.o && mv ../_plan5.tmp ../_plan5.cpython-312-x86_64-linux-gnu.so
