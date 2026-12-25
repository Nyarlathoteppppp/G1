#!/bin/bash
# usage: build.sh src.cpp modname outdir
cd /tmp/claude-0/s/952302915169/scratchpad/audit-lidar/src/lidar
uv run --offline --python 3.12 --with-requirements requirements.txt python -B - "$@" <<'PY'
import sys,sysconfig,subprocess,importlib.metadata,pybind11
src,mod,out=sys.argv[1:4]
eigen=importlib.metadata.distribution("cmeel-eigen").locate_file("cmeel.prefix/include/eigen3")
subprocess.run(["clang++","-std=c++17","-O3","-DNDEBUG","-DEIGEN_NO_DEBUG","-fPIC","-shared","-I"+str(eigen),"-I"+pybind11.get_include(),"-I"+sysconfig.get_path("include"),src,"-o",f"{out}/{mod}{sysconfig.get_config_var('EXT_SUFFIX')}"],check=True)
print("built",mod)
PY
