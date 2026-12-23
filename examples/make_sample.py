"""Build the single-station example directly from static XYZI and a complete Map2 job."""

import argparse
from pathlib import Path

import numpy as np

from map2.show_map import reconstruct, sample_cloud


def build(xyzi, job, output):
    # pack.py stores XYZ in signed millimetres and intensity in the fourth column.
    lidar = np.memmap(xyzi, dtype="<i2", mode="r").reshape(-1, 4)[::12, :3]
    cloud, _, cams, rows, _, _ = reconstruct(job / "map2", job)
    xyz, rgb, frames, _ = sample_cloud(cloud, cams, rows)
    cameras = np.asarray([row[2] for row in frames])
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("wb") as f:
        np.savez_compressed(f, lidar_xyz_mm=lidar, visual_xyz=xyz, visual_rgb=rgb, cameras=cameras)
    print(f"{output}  lidar={len(lidar):,}  visual={len(xyz):,}  cameras={len(cameras)}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("xyzi", type=Path, help="cloud.dat from pack.py")
    parser.add_argument("job", type=Path, help="pipeline.py job with frames.csv, frames/ and map2/")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    build(args.xyzi, args.job, args.out)
