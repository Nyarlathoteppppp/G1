"""Offline LocalPlanner replay. Input is a manifest of RGB + poses and precomputed routes.
All output is diagnostic. No ROS, DDS, motor SDK, network, microphones or camera access.
"""

import argparse
import json
import os
import platform
import resource
import sys
import time
from collections import Counter
from pathlib import Path

import numpy as np
from PIL import Image

ACTIONS = ("停", "前进", "左转", "右转")


def available_memory():
    """Sample host availability separately from PyTorch's device allocator on Linux."""
    if not sys.platform.startswith("linux"):
        return None
    with open("/proc/meminfo", encoding="ascii") as fp:
        for line in fp:
            if line.startswith("MemAvailable:"):
                return int(line.split()[1]) * 1024
    return None


def read(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def write(path, data):
    path.write_text(
        json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )


def summarise(rows):
    total = len(rows)
    if not total:
        return {"steps": 0}
    latency = np.array([v["elapsed_ms"] for v in rows])
    by_count = {}
    for n in sorted(set(v["input_count"] for v in rows)):
        vals = latency[[r["input_count"] == n for r in rows]]
        by_count[n] = dict(n=len(vals), median_ms=float(np.median(vals)))
    return dict(
        steps=total,
        actions=dict(Counter(v["advice"] for v in rows)),
        median_ms=float(np.median(latency)),
        p95_ms=float(np.percentile(latency, 95)),
        mean_ms=float(np.mean(latency)),
        initial_ms=rows[0]["elapsed_ms"],
        max_offset_m=max(v["offset_m"] for v in rows),
        by_image_count=by_count,
    )


def replay(args):
    manifest = read(args.manifest)
    base = args.manifest.resolve().parent
    jobs = []
    for file in manifest["routes"]:
        r = read(base / file)
        if args.scenario and r["scenario"] not in args.scenario:
            continue
        if r["map_id"] != manifest["map_id"]:
            raise ValueError("路线和照片位姿使用了不同的雷达坐标系")
        jobs.append(r)
    frames = manifest["observations"]
    if args.limit is not None:
        frames = frames[: args.limit]
    if not frames or not jobs:
        raise ValueError("没有匹配的观察帧或路线")
    args.out.mkdir(parents=True, exist_ok=False)
    result = dict(
        role="offline_open_loop",
        map_id=manifest["map_id"],
        device=args.device,
        machine=platform.machine(),
        system=platform.system(),
        interval_s=manifest["interval_s"],
        scenarios={},
        navigation_goal=None,
        available_before_bytes=available_memory(),
    )
    pending = []
    for r in jobs:
        name = r["scenario"]
        if r["status"] != "candidate" or len(r["path_m"]) < 2:
            result["scenarios"][name] = dict(status=r["status"], steps=0)
        else:
            pending.append(r)
    # No valid path means no learned step and no model load.
    if not pending:
        write(args.out / "summary.json", result)
        return result
    os.environ["HF_HUB_OFFLINE"] = "1"
    sys.path.insert(0, str(args.source.resolve()))
    import torch
    from lingbot_navi.local_planner import LocalPlanner, LocalPlannerOptions

    torch.set_num_threads(args.threads)
    use_cuda = args.device.startswith("cuda")
    use_mps = args.device == "mps"
    if use_cuda:
        torch.cuda.reset_peak_memory_stats(args.device)

    def sync():
        if use_cuda:
            torch.cuda.synchronize(args.device)
        if use_mps:
            torch.mps.synchronize()

    t = time.perf_counter()
    opts = LocalPlannerOptions(observation_interval_s=float(manifest["interval_s"]))
    planner = LocalPlanner.from_pretrained(
        args.weights / "local_planner/checkpoint.pt",
        args.weights / "navigation_transformer",
        device=args.device,
        options=opts,
    )
    model = planner._model
    if args.fp32:
        model.vision.float()
    if args.cache:
        from edge_cache import install

        cache = install(model)
    sync()
    result.update(
        load_s=time.perf_counter() - t,
        threads=args.threads,
        torch=torch.__version__,
        vision_dtype=str(next(model.vision.parameters()).dtype),
        head_dtype=str(next(model.head.parameters()).dtype),
        vision_parameters=sum(p.numel() for p in model.vision.parameters()),
        head_parameters=sum(p.numel() for p in model.head.parameters()),
        cached=args.cache,
        history_frames=planner._route_config.history_frames,
        mps_fallback=os.getenv("PYTORCH_ENABLE_MPS_FALLBACK") == "1" if use_mps else None,
    )
    if use_cuda:
        result.update(gpu=torch.cuda.get_device_name(args.device), cuda=torch.version.cuda)
    sampled = []
    print(
        "已加载局部规划器",
        args.device,
        result["vision_dtype"],
        "参数数",
        result["vision_parameters"] + result["head_parameters"],
        flush=True,
    )
    for route in pending:
        name = route["scenario"]
        # Rebuild a constant camera-height path for this flat floor recording.
        path = route["path_m"]
        z = manifest["route_z_m"]
        session = planner.start([[x, y, z] for x, y in path])
        if args.cache:
            cache.reset()
        rows = []
        for sample in frames:
            with Image.open(base / sample["rgb"]) as img:
                image = img.convert("RGB")
            sync()
            start = time.perf_counter()
            step = session.step(
                image, position=sample["position"], rotation_xyzw=sample["rotation_xyzw"]
            )
            sync()
            elapsed = (time.perf_counter() - start) * 1000
            data = step.to_dict()
            info = data["controller"]
            row = dict(
                frame=sample["frame"],
                elapsed_ms=elapsed,
                advice=ACTIONS[data["action"]],
                offset_m=info["route_input_window"]["match_offset_m"],
                input_count=len(info["observed_frame_indices"]),
                output=data,
            )
            if use_mps:
                row["mps_driver_bytes_after_step"] = torch.mps.driver_allocated_memory()
            available = available_memory()
            if available is not None:
                sampled.append(available)
            rows.append(row)
            if len(rows) == 1 or len(rows) % 5 == 0:
                print(
                    name,
                    sample["frame"],
                    row["input_count"],
                    row["advice"],
                    round(elapsed, 2),
                    "ms",
                    flush=True,
                )
        stats = summarise(rows)
        stats.update(status="replayed", path_length_m=route["length_m"])
        if args.cache:
            stats["cache"] = dict(cache.stats)
        result["scenarios"][name] = stats
        write(args.out / (Path(name).name + ".json"), rows)
        print(name, stats, flush=True)
    if use_cuda:
        result.update(
            cuda_peak_bytes=torch.cuda.max_memory_allocated(args.device),
            cuda_reserved_peak_bytes=torch.cuda.max_memory_reserved(args.device),
        )
    peak = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    result["global_transformer_loaded"] = "lingbot_navi.navigation_transformer" in sys.modules
    result["min_available_after_step_bytes"] = min(sampled, default=None)
    result["peak_rss_bytes"] = peak if sys.platform == "darwin" else peak * 1024
    write(args.out / "summary.json", result)
    return result


def main():
    p = argparse.ArgumentParser(description="只回放历史文件，输出预测诊断")
    p.add_argument("manifest", type=Path)
    p.add_argument("--source", required=True, type=Path, help="包含 lingbot_navi 目录的源码根目录")
    p.add_argument("--weights", required=True, type=Path)
    p.add_argument("--device", default="cpu", help="cpu 或 cuda:0")
    p.add_argument("--threads", type=int, default=5)
    p.add_argument("--scenario", action="append", help="只测指定情景，可多次选择")
    p.add_argument("--limit", type=int)
    p.add_argument("--fp32", action="store_true", help="通过官方检查后把视觉编码器转成 FP32")
    p.add_argument("--cache", action="store_true", help="复用本轮已编码的同帧特征")
    p.add_argument("--out", type=Path, required=True, help="新的回放结果目录")
    args = p.parse_args()
    if not replay(args)["scenarios"]:
        p.error("无场景")


if __name__ == "__main__":
    main()
