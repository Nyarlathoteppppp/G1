"""Compare held-out visual samples to the full laser map before and after refinement."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from .prepare import zero_based
from .solve import correct, voxels


def distances(problem, refined, lidar, frames=None):
    fit = problem["fit_frames"]
    keep = ~fit
    if frames is not None:
        keep[:] = False
        keep[zero_based(frames, len(fit))] = True
        if (keep & fit).any():
            raise ValueError("已用于点面拟合的帧不能列入留出评估")
    s = problem["samples"]
    mask = keep[s[:, -1].astype(int)] & (s[:, 2] > 0.2) & (s[:, 2] < 2.4)
    mask &= (s[:, 6] > 3.5) & (s[:, 7] < 8) & (np.abs(s[:, 5]) < 0.75)
    subset = s[mask]
    ids = subset[:, -1].astype(int)
    before = subset[:, :3].astype(float)
    after = correct(
        before, ids, problem["poses_c2w"][:, :3, 3], (refined["dp"], refined["R"], refined["ls"])
    )
    xyz = lidar[(lidar[:, 2] > -0.30) & (lidar[:, 2] < 2.90), :3]
    surface = cKDTree(voxels(xyz, 0.038))
    # No maximum query distance. Long-tail errors count in the same denominator.
    return ids + 1, surface.query(before)[0], surface.query(after)[0]


def rows(frame, before, after, groups):
    for label, (first, last) in groups.items():
        use = (frame >= first) & (frame <= last)
        a, b, f = before[use], after[use], frame[use]
        if not len(f):
            raise ValueError(f"{label} 没有合格留出样本，请检查拟合帧、区域和视角覆盖")
        views = np.unique(f)
        yield dict(
            group=label,
            views=len(views),
            samples=len(a),
            before_lt10cm_n=int((a < 0.1).sum()),
            after_lt10cm_n=int((b < 0.1).sum()),
            before_p50_cm=f"{100 * np.median(a):.2f}",
            after_p50_cm=f"{100 * np.median(b):.2f}",
            after_p90_cm=f"{100 * np.percentile(b, 90):.2f}",
            after_p95_cm=f"{100 * np.percentile(b, 95):.2f}",
            views_after_p50_gt20cm=sum(int(np.median(b[f == i]) > 0.20) for i in views),
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("problem", type=Path)
    parser.add_argument("refined", type=Path)
    parser.add_argument("lidar", type=Path)
    parser.add_argument("--selection", type=Path, help="指定全局留出帧号和汇总分组的 JSON")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    cfg = json.loads(args.selection.read_text(encoding="utf-8")) if args.selection else {}
    with np.load(args.problem) as problem, np.load(args.refined) as result:
        groups = dict(all=[1, len(problem["fit_frames"])], **cfg.get("groups", {}))
        data = distances(problem, result, np.load(args.lidar, mmap_mode="r"), cfg.get("frames"))
    report = list(rows(*data, groups))
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("x", newline="", encoding="utf-8") as out:
        writer = csv.DictWriter(out, fieldnames=list(report[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(report)
    print(report[0])


if __name__ == "__main__":
    main()
