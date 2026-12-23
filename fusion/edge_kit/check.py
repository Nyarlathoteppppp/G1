"""Read-only platform inventory. No SDK, robot interface, downloads or data collection."""

import json
import platform
import sys
from importlib.metadata import PackageNotFoundError, version
from pathlib import Path


def info():
    data = {
        "machine": platform.machine(),
        "system": platform.system(),
        "python": platform.python_version(),
    }
    l4t = Path("/etc/nv_tegra_release")
    if l4t.is_file():
        data["l4t"] = l4t.read_text().splitlines()[0].split(", BOARD")[0]
    for name in (
        "torch",
        "torchvision",
        "transformers",
        "qwen-vl-utils",
        "pillow",
        "safetensors",
        "numpy",
        "scipy",
    ):
        try:
            data[name] = version(name)
        except PackageNotFoundError:
            data[name] = None
    try:
        import torch

        data.update(cuda_available=torch.cuda.is_available(), torch_cuda_version=torch.version.cuda)
        if data["cuda_available"]:
            data.update(
                device=torch.cuda.get_device_name(0),
                free_total_bytes=torch.cuda.mem_get_info(0),
                bf16=torch.cuda.is_bf16_supported(),
            )
    except (OSError, ImportError, RuntimeError) as exc:
        data["torch_error"] = str(exc)
    return data


if __name__ == "__main__":
    result = info()
    print(json.dumps(result, indent=2, ensure_ascii=False))
    if "--require-cuda" in sys.argv and not result.get("cuda_available"):
        raise SystemExit(
            "此 Python 环境未提供 CUDA，无法运行 GPU 回放。请先查 JetPack 与 PyTorch 版本。"
        )
