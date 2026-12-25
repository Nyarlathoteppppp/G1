#!/bin/bash
# mk.sh ROOT: compiles only the planner of a private copy and links it with the other objects of b1 (same sources there). ROOT must lie below this directory.
set -e
D=/tmp/claude-0/s/952302915169/scratchpad/design/diagnosis; R=$(realpath "$1"); case "$R" in $D/*) ;; *) echo "not mine: $R"; exit 1;; esac
O=$R/obj; mkdir -p $O; O_=$D/b1/CMakeFiles/_core.dir/src
F="-D_core_EXPORTS -I$R/realtime/cpp/include -isystem /usr/include/python3.12 -isystem /home/user/venvs/rt/lib/python3.12/site-packages/pybind11/include -isystem /usr/include/eigen3 -O3 -DNDEBUG -std=gnu++17 -fPIC -fvisibility=hidden -Wall -Wextra -fno-math-errno -fno-trapping-math -march=native -flto=1 -fno-fat-lto-objects -fopenmp"
for f in planner bind_planner; do nice -n 5 c++ $F -c $R/realtime/cpp/src/$f.cpp -o $O/$f.o; done
nice -n 5 c++ -fPIC -O3 -DNDEBUG -flto=1 -shared -o $O/_core.so $(ls $O_/*.o | grep -v planner) $O/planner.o $O/bind_planner.o /usr/lib/gcc/x86_64-linux-gnu/13/libgomp.so /usr/lib/x86_64-linux-gnu/libpthread.a
mv $O/_core.so $R/realtime/_core.cpython-312-x86_64-linux-gnu.so; echo built $R
