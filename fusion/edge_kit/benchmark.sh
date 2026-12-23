#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1 HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 OMP_NUM_THREADS=5
runner="${PYTHON_BIN:-python3}"
mode="${1:-check}"
if [ "$mode" = check ]; then
  exec "$runner" -B check.py
fi
case "$mode" in
  cuda) "$runner" -B check.py --require-cuda; opts=(--device cuda:0) ;;
  cpu) "$runner" -B check.py; opts=(--device cpu --fp32) ;;
  *) echo '可用参数 check、cuda 或 cpu' >&2; exit 2 ;;
esac
dest="${2:-results/$mode-$(date +%Y%m%d-%H%M%S)}"
mkdir -p "$dest"
"$runner" -B check.py > "$dest/platform.json"
for run in baseline cached; do
  extra=()
  if [ "$run" = cached ]; then extra=(--cache); fi
  "$runner" -Bu edge_replay.py study/replay.json --source source --weights weights "${opts[@]}" ${extra[@]+"${extra[@]}"} --out "$dest/$run"
done
"$runner" -B audit_replay.py study/replay.json "$dest/baseline" "$dest/cached" --out "$dest/audit.json"
echo "回放结果 $dest"
