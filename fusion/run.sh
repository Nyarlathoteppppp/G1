#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
export PATH="/opt/homebrew/bin:$HOME/.local/bin:$PATH"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
uv_args=(--python 3.12 --with-requirements requirements.txt)
if [[ ${1:-} == setup ]]; then
  exec uv run "${uv_args[@]}" python -B -c 'import numpy, scipy, PIL, plyfile; print("NumPy", numpy.__version__, "SciPy", scipy.__version__, "Pillow", PIL.__version__)'
fi
runner=(uv run --offline "${uv_args[@]}" python -B)
case "${1:-}" in
  test)
    "${runner[@]}" -m unittest discover -s tests
    "${runner[@]}" -m unittest discover -s alignment
    exec "${runner[@]}" -m unittest discover -s multiclip -t . ;;
  site)
    shift
    exec "${runner[@]}" fieldkit.py "$@" ;;
  example)
    shift
    exec "${runner[@]}" example.py "$@" ;;
  demo)
    shift
    exec "${runner[@]}" -m demo.build "$@" ;;
  "") echo '用法：bash run.sh setup | example | test | demo | site | 脚本名.py [参数]' ;;
  *) exec "${runner[@]}" "$@" ;;
esac
