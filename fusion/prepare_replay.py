"""Build a portable open-loop case from one measured site and a named stop."""

import argparse
import shutil
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from edge_plan import trial
from sitefusion.catalog import write_json
from sitefusion.data import Dataset, read_json


def observations(ds, first, last, out):
    """Treat the optical centre as a proxy for the body, with +X pointing forward."""
    if not (1 <= first <= last <= ds.n):
        raise ValueError("帧范围超出配准片段")
    bad = np.flatnonzero(~ds.ok[first - 1 : last]) + first
    if len(bad):
        raise ValueError(f"第 {bad[0]} 帧未通过配准核验，请选连续可用片段")
    # Axis change from FLU (forward/left/up) into the optical frame (right/down/forward).
    body_to_cam = np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]])
    rows = []
    (out / "photos").mkdir()
    for f in range(first, last + 1):
        R = ds.rot[f - 1] @ body_to_cam
        p = ds.centres[f - 1]
        image = ds.frame_path(f)
        local = "photos/" + image.name
        shutil.copyfile(image, out / local)
        q = Rotation.from_matrix(R).as_quat()
        rows.append(dict(frame=f, rgb=local, position=p.tolist(), rotation_xyzw=q.tolist()))
    return rows


def prepare(site, poi, stands, grid, name, first, last, interval_s, radius_mm, out):
    ds = Dataset(site)
    grid = read_json(grid)
    if ds.cfg["map_id"] != grid["map_id"]:
        raise ValueError("照片位姿和栅格的底图版本不同")
    if not (1 <= first <= last <= ds.n and interval_s > 0):
        raise ValueError("使用实际抽帧间隔和配准片段内的一基帧号")
    path = trial(
        read_json(poi), read_json(stands), grid, ds.centres[first - 1, :2].tolist(), name, radius_mm
    )
    print("首帧起点", path["start_m"], "路线", path["status"], "长度（米）", path["length_m"])
    out.mkdir(parents=True, exist_ok=False)
    write_json(out / "route.json", path)
    if path["status"] != "candidate":
        print("仅保存路线诊断。无待跟随路线，未复制照片，未创建局部模型任务。")
        return path
    views = observations(ds, first, last, out)
    write_json(
        out / "replay.json",
        dict(
            role="phone_open_loop",
            map_id=path["map_id"],
            interval_s=interval_s,
            route_z_m=views[0]["position"][2],
            observations=views,
            routes=["route.json"],
            notes="以手机光心和朝向代替机体，路线高度取首帧光心高度。画面与位姿沿录制过程变化，预测不反馈。",
        ),
    )
    print(out / "replay.json")
    return path


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="从已配准的连续片段构造本机开环回放，不接设备")
    for key in ("site", "poi", "stands", "grid"):
        parser.add_argument(key, type=Path)
    parser.add_argument("--name", required=True)
    parser.add_argument("--first", required=True, type=int)
    parser.add_argument("--last", required=True, type=int)
    parser.add_argument("--interval-s", required=True, type=float)
    parser.add_argument("--radius-mm", required=True, type=int)
    parser.add_argument("--out", required=True, type=Path)
    try:
        prepare(**vars(parser.parse_args()))
    except (ValueError, OSError, KeyError) as exc:
        parser.error(str(exc))
