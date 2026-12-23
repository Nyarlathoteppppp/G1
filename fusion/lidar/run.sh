#!/bin/bash
set -euo pipefail
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1 NUMEXPR_NUM_THREADS=1
export PYTHONDONTWRITEBYTECODE=1
here="$(cd "$(dirname "$0")" && pwd)"
uv_args=(--python 3.12 --with-requirements "$here/requirements.txt")
if [[ ${1:-} == setup ]]; then
  exec uv run "${uv_args[@]}" python -B -c 'import pybind11, numpy, scipy, PIL; from importlib.metadata import version; print("pybind11", pybind11.__version__, "cmeel-eigen", version("cmeel-eigen"))'
fi
exec uv run --offline "${uv_args[@]}" python -B "$here/map.py" "$@"
