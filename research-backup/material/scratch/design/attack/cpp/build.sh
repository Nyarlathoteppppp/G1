#!/bin/bash
# builds _plan2 next to this file, one process
cd "$(dirname "$0")"; set -e
F="-O3 -DNDEBUG -std=gnu++17 -fPIC -fvisibility=hidden -fno-math-errno -fno-trapping-math -march=native -fopenmp -Dg1rt=g1rt2 -I. -I/tmp/claude-0/s/952302915169/scratchpad/design/attack/wt/realtime/cpp/include -isystem /usr/include/python3.12 -isystem /home/user/venvs/rt/lib/python3.12/site-packages/pybind11/include -isystem /usr/include/eigen3"
[[ bind2.o -nt bind2.cpp && bind2.o -nt planner2.hpp ]] || g++ $F -c bind2.cpp -o bind2.o
g++ $F -c plan2.cpp -o plan2.o
g++ -shared -fopenmp -o ../_plan2.cpython-312-x86_64-linux-gnu.so.tmp bind2.o plan2.o && mv ../_plan2.cpython-312-x86_64-linux-gnu.so.tmp ../_plan2.cpython-312-x86_64-linux-gnu.so
