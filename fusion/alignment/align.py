# /// script
# requires-python = ">=3.10"
# dependencies = ["numpy", "scipy", "pillow"]
# ///
"""Local Map2-to-lidar registration. All anchor and check distances are 3D metres."""

from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
from itertools import combinations
import json
from math import comb
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.spatial import cKDTree


@dataclass
class Similarity:
    scale: float
    R: np.ndarray
    t: np.ndarray

    def apply(self, points):
        return self.scale * (points @ self.R.T) + self.t

    def poses(self, P):
        result = np.broadcast_to(np.eye(4), P.shape).copy()
        result[:, :3, :3] = self.R @ P[:, :3, :3]
        result[:, :3, 3] = self.apply(P[:, :3, 3])
        return result


def solve(x, y, weights=None):
    """Weighted least squares with a proper rotation. A plane is OK, a line is not."""
    w = np.ones(len(x)) if weights is None else weights
    w = w / w.sum()
    a, b = w @ x, w @ y
    u, v = x - a, y - b
    U, S, Vt = np.linalg.svd((u * w[:, None]).T @ v)
    if S[0] <= 0 or S[1] < 0.0025 * S[0]:
        raise ValueError("配准点共线或基线退化，请向另一侧及不同高度补点")
    J = np.array([1.0, 1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = (Vt.T * J) @ U.T
    s = (S @ J) / (w @ np.sum(u * u, axis=1))
    return Similarity(float(s), R, b - s * (R @ a))


def errors(T, x, y):
    return np.linalg.norm(T.apply(x) - y, axis=1)


def robust(x, y, tol, solver=solve):
    """Three-point RANSAC. Check points are never passed to this function."""
    n = len(x)
    if n < 3:
        raise ValueError("至少需要 3 个不共线的 fit 地标")
    if comb(n, 3) <= 1000:
        triplets = combinations(range(n), 3)
    else:
        rng = np.random.default_rng(827)
        triplets = (rng.choice(n, 3, replace=False) for _ in range(1000))
    best, mask = None, None
    for ids in triplets:
        ix = list(ids)
        try:
            T = solver(x[ix], y[ix])
        except ValueError:
            continue
        e = errors(T, x, y)
        keep = e <= tol
        score = (int(keep.sum()), -float(np.sum(np.minimum(e, tol) ** 2)))
        if best is None or score > best:
            best, mask = score, keep
    if mask is None:
        raise ValueError("地标退化，检查对应关系并增加非共线的 fit 地标")
    for _ in range(8):
        if mask.sum() < 3 or mask.sum() * 2 <= n:
            raise ValueError("fit 地标失配，没有过半且至少 3 点的几何一致集")
        T = solver(x[mask], y[mask])
        keep = errors(T, x, y) <= tol
        if np.array_equal(mask, keep):
            return T, keep
        mask = keep
    raise ValueError("fit 一致集不稳定，请核对重复结构及错误对应")


@dataclass
class Clip:
    first: int
    P: np.ndarray
    K: np.ndarray
    Z: np.ndarray
    C: np.ndarray

    def landmark(self, row, ground=None):
        method = row.get("method", "floor" if ground is not None else "depth")
        if (method == "floor") != (ground is not None):
            raise ValueError("地面约束要求该段所有地标均取固定结构的落地点，使用 floor 方法")
        if method not in ("depth", "triangulate", "floor") or not row["views"]:
            raise ValueError(f"{row['name']} 缺少观测或 method 不支持")
        origins, rays, points = [], [], []
        h, w = self.Z.shape[1:]
        for num, u, v in row["views"]:
            i = num - self.first
            if type(num) is not int or not 0 <= i < len(self.P) or not 0 <= u < 1 or not 0 <= v < 1:
                raise ValueError(f"{row['name']} 源帧号或归一化坐标越界")
            centre = self.P[i, :3, 3]
            ray = self.P[i, :3, :3] @ np.linalg.solve(self.K[i], [w * u, h * v, 1])
            if method == "floor":
                origin, level, _ = ground
                normal = level[2]
                height = (centre - origin) @ normal
                if height <= 0 or ray @ normal >= 0:
                    raise ValueError(f"{row['name']} 第 {num} 帧没有朝向相机下方的地面")
                points.append(centre - ray * (height / (ray @ normal)))
            elif method == "triangulate":
                origins.append(centre)
                rays.append(ray / np.linalg.norm(ray))
            else:
                x, y = int(u * w), int(v * h)
                z = self.Z[i, max(0, y - 2) : y + 3, max(0, x - 2) : x + 3]
                z = z[np.isfinite(z) & (z > 0)]
                if not z.size:
                    raise ValueError(f"{row['name']} 第 {num} 帧缺少有效深度")
                points.append(centre + ray * np.median(z))
        if method == "floor":
            return np.mean(points, axis=0)
        if method == "depth":
            return np.median(points, axis=0)
        a = np.asarray(rays)
        M = np.eye(3) - a[:, :, None] * a[:, None, :]
        if len(a) < 2 or np.linalg.cond(M.sum(0)) > 1e4:
            raise ValueError(f"{row['name']} 三角化视差不足，请拉开拍摄基线")
        pt = np.linalg.solve(M.sum(0), np.einsum("ijk,ik->j", M, origins))
        if np.any(np.sum((pt - origins) * a, axis=1) <= 0):
            raise ValueError(f"{row['name']} 三角化交点落在相机后方")
        return pt

    def samples(self, i, T, qmin):
        """Even pixel grid. Keep reliable, non-horizontal surfaces in a z-up map."""
        z, c = self.Z[i], self.C[i]
        v, u = np.mgrid[2 : z.shape[0] - 2 : 6, 2 : z.shape[1] - 2 : 6]
        u, v = u.ravel(), v.ravel()
        R = T.R @ self.P[i, :3, :3] @ np.linalg.inv(self.K[i])

        def back(x, y):
            return np.c_[x, y, np.ones_like(x)] @ R.T * z[y, x, None]

        with np.errstate(invalid="ignore", divide="ignore"):
            p = back(u, v)
            dx = back(u + 2, v) - back(u - 2, v)
            dy = back(u, v + 2) - back(u, v - 2)
            normal = np.cross(dx, dy)
            normal /= np.linalg.norm(normal, axis=1, keepdims=True)
            dist = np.linalg.norm(p, axis=1)
            angle = np.abs((normal * p).sum(1) / dist)
            ok = (
                (c[v, u] >= qmin)
                & (z[v, u] > 0)
                & (dist * T.scale < 8)
                & (angle > 0.2)
                & (np.abs(normal[:, 2]) < 0.75)
            )
        # Reuse the same visual samples to measure the change after optimization.
        return p[ok] @ T.R + self.P[i, :3, 3]


def prediction_files(folder):
    manifest = folder / "manifest.json"
    if manifest.is_file():
        info = json.loads(manifest.read_text(encoding="utf-8"))
        names = info["completed_outputs"]
        if info.get("pose_convention", "C2W") != "C2W":
            raise ValueError("只支持 Map2 原生 C2W 相机位姿")
    else:
        return sorted(folder.glob("[0-9]*_[0-9]*.npz"))
    return [folder / name for name in names]


def read_clip(folder, first, last):
    if not 1 <= first <= last:
        raise ValueError("请指定连续的源帧区间 1 ≤ first ≤ last")
    found = {}
    for path in prediction_files(folder):
        with np.load(path) as data:
            ids = [
                (j, int(n) + 1)
                for j, n in enumerate(data["raw_indices"])
                if first <= int(n) + 1 <= last
            ]
            if not ids:
                continue
            P, K, Z, C = (data[key] for key in ("poses_c2w", "intrinsics", "depth", "depth_conf"))
            if Z.ndim == 4 and Z.shape[-1] == 1:
                Z = Z[..., 0]
            if C.ndim == 4 and C.shape[-1] == 1:
                C = C[..., 0]
            for j, num in ids:
                if num in found:
                    raise ValueError(f"重复的源帧 {num}，不要合并不同坐标系的推理批次")
                found[num] = P[j], K[j], Z[j], C[j]
    missing = sorted(set(range(first, last + 1)) - set(found))
    if missing:
        raise ValueError(f"缺少 Map2 预测的源帧 {missing}，请选择连续区间")
    P, K, Z, C = (np.stack(arrays) for arrays in zip(*(found[f] for f in sorted(found))))
    n = len(P)
    if (
        P.shape != (n, 4, 4)
        or K.shape != (n, 3, 3)
        or Z.ndim != 3
        or C.shape != Z.shape
        or not np.isfinite(K).all()
        or not np.isfinite(P).all()
    ):
        raise ValueError("Map2 的位姿、内参、深度或置信度格式不一致")
    P, K = P.astype(float), K.astype(float)
    U, S, Vt = np.linalg.svd(P[:, :3, :3])
    if not np.allclose(S, 1, atol=1e-3) or (np.linalg.det(U @ Vt) < 0).any():
        raise ValueError("Map2 旋转矩阵含尺度或镜像，请核对原始坐标约定")
    P[:, :3, :3] = U @ Vt
    return Clip(first, P, K, Z, C)


def refine(T, tree, x, y, surface, tol):
    """Trimmed point-to-point ICP. Inlier anchors and surface hits have equal total weight."""
    report = {"iterations": 0, "samples": len(surface)}
    if not len(surface) or not tree.n:
        return T, dict(report, reason="无用于表面优化的重叠样本")
    for _ in range(10):
        d, ix = tree.query(T.apply(surface), distance_upper_bound=tol)
        ok = np.isfinite(d)
        report["hits"] = int(ok.sum())
        if ok.sum() < 60:
            return T, dict(report, reason="近邻不足，终止表面优化")
        w = 1 / (1 + (d[ok] / (0.5 * tol)) ** 2)
        proposal = solve(
            np.vstack([x, surface[ok]]),
            np.vstack([y, tree.data[ix[ok]]]),
            np.r_[np.full(len(x), 1 / len(x)), w / w.sum()],
        )
        if np.max(errors(proposal, x, y)) > tol:
            return T, dict(report, reason="微调超出地标内点误差预算")
        report["iterations"] += 1
        change = np.max(np.linalg.norm(proposal.apply(x) - T.apply(x), axis=1))
        T = proposal
        if change < 0.0001:
            break
    return T, report


def fit_clip(clip, anchors, lidar, cfg):
    tol, check_tol = (
        float(cfg.get(key, val)) for key, val in (("fit_tol_m", 0.12), ("check_tol_m", 0.12))
    )
    qmin = float(cfg.get("min_confidence", 3.5))
    min_count = int(cfg.get("min_samples", 60))
    min_ratio = float(cfg.get("min_ratio", 0.55))
    if min(tol, check_tol) <= 0 or min_count < 1 or not 0 < min_ratio <= 1:
        raise ValueError("误差与样本数须为正，min_ratio 在 (0,1] 内")
    if any(row["role"] not in ("fit", "check") for row in anchors):
        raise ValueError("地标 role 仅支持 fit/check")
    if len(set(a["name"] for a in anchors)) != len(anchors):
        raise ValueError("每个地标只应有一条记录，多帧观测合并到 views")
    fit = np.array([a["role"] == "fit" for a in anchors], dtype=bool)
    if fit.all():
        raise ValueError("需要独立的 check 地标")
    ground, floor_stats, solver = None, None, solve
    if "floor_z_m" in cfg:
        # The CLI can run this file directly or load it as alignment.align.
        if __package__:
            from .floor import camera_floor, floor_similarity
        else:
            from floor import camera_floor, floor_similarity
        if cfg.get("surface"):
            raise ValueError("自由三维表面微调会破坏地面约束，请关闭 surface")
        level = float(cfg["floor_z_m"])
        ground, ratio = camera_floor(clip)
        target = (np.array([0.0, 0.0, level]), np.eye(3), 0)
        floor_stats = dict(z_m=level, inlier_fraction=ratio, normal_visual=ground[1][2].tolist())

        def solver(x, y):
            return Similarity(*floor_similarity(x, y, ground, target))

    X = np.stack([clip.landmark(a, ground) for a in anchors])
    Y = np.asarray([a["lidar_xyz"] for a in anchors], dtype=float)
    if Y.shape != X.shape or not np.isfinite(Y).all():
        raise ValueError("每个地标需要 3 个有限的米制雷达坐标")
    if len(np.unique(Y, axis=0)) != len(Y) or len(np.unique(X, axis=0)) != len(X):
        raise ValueError("地标坐标重复，请分开配准与核验地标")
    if floor_stats and not np.allclose(Y[:, 2], floor_stats["z_m"], atol=1e-6, rtol=0):
        raise ValueError("地面模式的每个 lidar_xyz 必须使用同一个实测地面高度 floor_z_m")
    base, keep = robust(X[fit], Y[fit], tol, solver)
    used = fit.copy()
    used[fit] = keep
    x, y = X[used], Y[used]
    keys = [num for i, a in enumerate(anchors) if used[i] for num, _, _ in a["views"]]
    start, end = min(keys), max(keys)
    if lidar.ndim != 2 or lidar.shape[1] not in (3, 4):
        raise ValueError("雷达图应为米制 N×3 或 N×4")
    tree = cKDTree(lidar[:, :3])
    samples = [clip.samples(i, base, qmin) for i in range(len(clip.P))]
    T, refinement = base, None
    if cfg.get("surface", False):
        # Exclude check frames plus a spatial buffer in the initial visual solution.
        # No held-out lidar_xyz is used to form, score or choose a transform.
        held = {n for a in anchors if a["role"] == "check" for n, _, _ in a["views"]}
        group = [
            p[::4] for n, p in enumerate(samples, clip.first) if start <= n <= end and n not in held
        ]
        surface = np.vstack(group) if group else np.empty((0, 3))
        distance = cKDTree(base.apply(X[~fit])).query(base.apply(surface))[0]
        T, refinement = refine(base, tree, x, y, surface[distance > 0.50], tol)
        refinement["withheld_frames"] = sorted(held)
    e = errors(T, X, Y)
    check = e[~fit]
    passed = bool(np.max(check) <= check_tol)
    points = []
    for i, a in enumerate(anchors):
        points.append(
            dict(
                name=a["name"],
                role=a["role"],
                method=a.get("method", "floor" if floor_stats else "depth"),
                inlier=bool(used[i]) if fit[i] else None,
                target_m=Y[i].tolist(),
                predicted_m=T.apply(X[i]).tolist(),
                error_m=float(e[i]),
            )
        )
    frames = []
    for i, p in enumerate(samples):
        src = clip.first + i
        d = tree.query(T.apply(p), distance_upper_bound=0.10)[0]
        n = int(np.isfinite(d).sum())
        ratio = n / len(p) if len(p) else 0.0
        notes = []
        if not passed:
            notes.append("核验点超差")
        if not start <= src <= end:
            notes.append("超出内点观测时段")
        if len(p) < min_count:
            notes.append("非水平面样本不足")
        elif ratio < min_ratio:
            notes.append("雷达重叠不足或局部失配")
        frames.append(
            dict(
                frame=i + 1,
                source_frame=src,
                region=cfg.get("region", "局部片段"),
                support_n=len(p),
                support_10=n,
                ratio=ratio,
                paint_eligible=not notes,
                reason="、".join(notes),
            )
        )
    eligible = np.asarray([r["paint_eligible"] for r in frames], dtype=bool)
    flags = []
    if floor_stats:
        flags.append("地面约束的地标误差只检验平面落点，请另查高处表面")
    if len(x) == 3:
        flags.append("仅最少三个内点，建议增加控制地标")
    if not keep.all():
        flags.append("存在被剔除的配准点，请检查重复结构、遮挡或深度漂移")
    if len(check) == 1:
        flags.append("仅一处独立核验，无法判断其他区域偏差")
    if not passed:
        flags.append("核验点超差，全部帧仅供排查")
    if not eligible.any():
        flags.append("没有可供上色的帧，请检查覆盖、配准和置信度")
    elif not eligible.all():
        flags.append("存在未通过局部覆盖或时段检查的帧，详见 frames.csv")
    if refinement and "reason" in refinement:
        flags.append(refinement["reason"])
    quality = dict(
        status="review" if not eligible.any() else "partial" if not eligible.all() else "ok",
        warnings=flags,
        scale_m_per_unit=T.scale,
        rotation=T.R.tolist(),
        translation_m=T.t.tolist(),
        fit_count=int(fit.sum()),
        inliers=int(keep.sum()),
        fit_rmse_m=float(np.sqrt(np.mean(e[used] ** 2))),
        check_count=len(check),
        check_rmse_m=float(np.sqrt(np.mean(check**2))),
        check_max_m=float(check.max()),
        checks_passed=passed,
        anchors=points,
        source_fit_window=[start, end],
        eligible_count=int(eligible.sum()),
        surface=refinement,
        limits=dict(
            fit_tol_m=tol,
            check_tol_m=check_tol,
            min_confidence=qmin,
            min_samples=min_count,
            min_ratio=min_ratio,
            neighbor_m=0.10,
        ),
    )
    if floor_stats:
        quality["floor"] = floor_stats
    return T, eligible, quality, frames


def run(config, out):
    config, out = Path(config), Path(out)
    cfg = json.loads(config.read_text(encoding="utf-8"))
    folder, images, lidar = (config.parent / cfg[key] for key in ("map2", "frames", "lidar"))
    if images.resolve() == (out / "frames").resolve():
        raise ValueError("请将降采样帧输出到不同于源 JPEG 的目录")
    clip = read_clip(folder, cfg["first"], cfg["last"])
    T, ok, quality, rows = fit_clip(clip, cfg["anchors"], np.load(lidar, mmap_mode="r"), cfg)
    h, w = clip.Z.shape[1:]
    quality.update(
        first=clip.first,
        last=cfg["last"],
        input_frames=str(images.resolve()),
        resolution_wh=[w, h],
        frame_count=len(ok),
    )
    (out / "frames").mkdir(parents=True, exist_ok=True)
    for record in rows:
        name = images / f"{record['source_frame']:04d}.jpg"
        with Image.open(name) as im:
            if abs(im.width / im.height - w / h) > 0.01:
                raise ValueError(f"{name} 与预测深度宽高比不同，请先复现原始裁剪方式")
            rgb = im.convert("RGB").resize((w, h), Image.Resampling.LANCZOS)
            rgb.save(out / "frames" / f"{record['frame']:04d}.jpg", quality=95)
    np.save(out / "depth.npy", (clip.Z * T.scale).astype(np.float32))
    np.save(out / "confidence.npy", clip.C.astype(np.float32))
    with (out / "frames.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    (out / "quality.json").write_text(
        json.dumps(quality, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )
    np.savez(
        out / "poses.npz",
        poses_c2w=T.poses(clip.P),
        intrinsics=clip.K,
        paint_eligible=ok,
        source_frames=np.arange(clip.first, clip.first + len(ok)),
    )
    return quality


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    try:
        q = run(args.config, args.out)
    except (KeyError, ValueError, OSError, np.linalg.LinAlgError) as exc:
        parser.error(str(exc))
    print(
        json.dumps(
            {
                k: v
                for k, v in q.items()
                if k not in ("rotation", "translation_m", "anchors", "input_frames")
            },
            ensure_ascii=False,
        )
    )
    if not q["eligible_count"]:
        raise SystemExit(3)


if __name__ == "__main__":
    main()
