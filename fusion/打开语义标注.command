#!/bin/zsh
set -euo pipefail
cfg="${1:-}"
if [[ -n "$cfg" ]]; then cfg="${cfg:a}"; fi
cd "${0:A:h}"
export PATH="/opt/homebrew/bin:$HOME/.local/bin:$PATH"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
if [[ -z "$cfg" ]]; then
  cfg="$(osascript -e 'POSIX path of (choose file with prompt "选择配准结果中的 site.json")')"
fi
echo "正在读取场地地图。关闭此终端或按 Ctrl+C 可停止本机服务。"
exec bash run.sh workbench.py "$cfg" serve --open
