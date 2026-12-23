"""Assemble a private offline benchmark from a recorded study and verified models."""

import argparse
import json
import shutil
from pathlib import Path

ROOT = Path(__file__).resolve().parent


def collect(source, weights, case, out):
    out.mkdir(parents=True, exist_ok=False)

    def copy(base, folder, name):
        dest = out / folder / name
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(base / name, dest)

    for name in ("check.py", "benchmark.sh", "README.md"):
        copy(ROOT / "edge_kit", "", name)
    for name in ("audit_replay.py", "edge_replay.py", "edge_cache.py"):
        copy(ROOT, "", name)
    for name in (
        "LICENSE",
        "NOTICE",
        "licenses/LICENSE.Qwen3.5",
        "licenses/LICENSE.pi3",
        "lingbot_navi/__init__.py",
        "lingbot_navi/vision.py",
        "lingbot_navi/spatial_encoding.py",
    ):
        copy(source, "source", name)
    for mod in ("__init__", "api", "checkpoint", "controller", "head", "history", "route", "vision"):
        copy(source, "source", f"lingbot_navi/local_planner/{mod}.py")
    for name in (
        "local_planner/checkpoint.pt",
        "navigation_transformer/model.safetensors",
        "navigation_transformer/config.json",
        "navigation_transformer/processor_config.json",
    ):
        copy(weights, "weights", name)
    copy(case, "study", "replay.json")
    spec = json.loads((case / "replay.json").read_text(encoding="utf-8"))
    # Only replay inputs, never the source clips, API settings or parent directory.
    for name in list(spec["routes"]) + [r["rgb"] for r in spec["observations"]]:
        (case / name).resolve().relative_to(case.resolve())
        copy(case, "study", (case / name).resolve().relative_to(case.resolve()))
    print("已打包", out, "含实景照片", len(spec["observations"]), "张")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    for key in ("source", "weights", "case", "out"):
        parser.add_argument(key, type=Path)
    collect(**vars(parser.parse_args()))
