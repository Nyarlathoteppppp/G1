#!/bin/bash
# Entry point of the real-time system.
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; root="$(dirname "$here")"
venv="${G1RT_VENV:-$here/.venv}"; py="$venv/bin/python"
build="${G1RT_BUILD:-$here/cpp/build}"
gym="${G1_RL_GYM:-$here/third_party/unitree_rl_gym}"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PATH="$HOME/.local/bin:$PATH"

usage() {
  cat <<'TEXT'
bash realtime/run.sh <command>
  setup                     Python environment (uv, CPython 3.12) in realtime/.venv or $G1RT_VENV
  build                     C++ core; needs cmake, a C++17 compiler, Eigen 3.3+ and OpenMP
  sim-assets                public G1 model and walking policy (unitree_rl_gym, BSD-3), only for the simulation
  test [pytest options]     unit tests; tests of missing optional parts are skipped
  sim [scene] [options]     simulated robot, control, mapping and viewer: office | crossing | ledge | corridor
  bench <name> [options]    a module of realtime/benchmarks
  adapter [options]         robot adapter, read-only and in shadow mode unless told otherwise ($G1_DDS_PYTHON)
  probe [options]           read-only look at a robot, the first thing to run on a new one ($G1_DDS_PYTHON)
  <anything else>           command of realtime.runtime.app: run, control, mapping, camera, status, arm, disarm, cancel, goto,
                            explore, find, forbid, allow, save, record, play, info; add -h for its options
TEXT
}

need() { [[ -x "$py" ]] || { echo "no environment in $venv, run: bash realtime/run.sh setup" >&2; exit 1; }; }
dds() {
  local exe="${G1_DDS_PYTHON:-}"
  [[ -x "$exe" ]] || { echo "set G1_DDS_PYTHON to the interpreter of the adapter environment, see docs/realtime/g1-adapter.md" >&2; exit 1; }
  cd "$root"; exec "$exe" -m "$@"
}

command="${1:-}"; [[ $# -gt 0 ]] && shift
case "$command" in
  ""|help|-h|--help) usage ;;
  setup)
    [[ -x "$py" ]] || uv venv --python 3.12 "$venv"
    uv pip install --python "$py" -r "$here/requirements.txt"
    echo "$root" > "$("$py" -c 'import site; print(site.getsitepackages()[0])')/g1rt.pth" ;;
  build)
    need
    cmake -S "$here/cpp" -B "$build" -DPython_EXECUTABLE="$py" -DCMAKE_BUILD_TYPE=Release
    cmake --build "$build" --parallel "$(nproc)"
    cd "$root"; "$py" -c 'from realtime import _core; print("built", _core.__file__)' ;;
  sim-assets)
    [[ -e "$gym" ]] || git clone --filter=blob:none https://github.com/unitreerobotics/unitree_rl_gym "$gym"
    git -C "$gym" -c advice.detachedHead=false checkout -q 276801e46c5d433564f24658bac64f254b7d2d4b
    ls -l "$gym/deploy/pre_train/g1/motion.pt" ;;
  test)
    need; cd "$root"
    exec "$py" -m pytest -q -p no:cacheprovider realtime/tests "$@" ;;
  sim)
    need; cd "$root"
    scene="${1:-office}"; [[ $# -gt 0 ]] && shift
    exec "$py" -m realtime.runtime.app run --sim "$scene" --camera forward --viewer "$@" ;;
  bench)
    need; cd "$root"
    [[ $# -gt 0 ]] || { ls "$here/benchmarks" | sed -n 's/^\([a-z].*\)\.py$/  \1/p'; exit 1; }
    name="$1"; shift
    exec "$py" -m "realtime.benchmarks.$name" "$@" ;;
  adapter) dds realtime.g1_adapter "$@" ;;
  probe) dds realtime.g1_adapter.probe "$@" ;;
  *)
    need; cd "$root"
    exec "$py" -m realtime.runtime.app "$command" "$@" ;;
esac
