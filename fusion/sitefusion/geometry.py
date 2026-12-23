"""Project named surface points between RGB frames, always tied to a measured LiDAR row."""

import numpy as np
from scipy.spatial.distance import pdist


def normalise_views(ds, views):
    out = []
    frames = set()
    for v in views:
        f = v["frame"]
        ds.frame_path(f)
        if f in frames:
            raise ValueError(f"第 {f} 帧重复选点，请在原照片上修正")
        frames.add(f)
        u, vv = map(float, v["uv"])
        if not (0 <= u < ds.w and 0 <= vv < ds.h):
            raise ValueError(f"第 {f} 帧的标记不在原图内")
        state, source = v["state"], v["source"]
        if state not in {"accepted", "pending", "rejected"} or source not in {
            "manual",
            "corrected",
            "projection",
            "imported",
        }:
            raise ValueError("核对状态或来源无法识别")
        if state == "accepted" and not ds.ok[f - 1]:
            raise ValueError(f"第 {f} 帧缺少配准支持，不能用于物体定位")
        row = dict(frame=f, uv=[u, vv], state=state, source=source)
        for key in ("gap_cm", "baseline_m", "region"):
            if key in v:
                row[key] = v[key]
        out.append(row)
    return out


def manual(views):
    # Re-accepting a projection of a 3D point cannot add an independent constraint.
    return [v for v in views if v["state"] == "accepted" and v["source"] in {"manual", "corrected"}]


def fit(ds, views):
    marks = manual(views)
    if not marks:
        return None
    ids = np.array([v["frame"] - 1 for v in marks])
    uv = np.array([v["uv"] for v in marks])
    samples = [ds.patch(i, p) for i, p in zip(ids, uv)]
    pred = np.stack([v[0] for v in samples])
    centre = np.median(pred, axis=0)
    if len(ids) == 1:
        distance, row = ds.tree.query(centre)
        rows = np.array([row]) if distance <= ds.radius else np.empty(0, dtype=int)
    else:
        rows = np.asarray(ds.tree.query_ball_point(centre, ds.radius), dtype=int)
    if len(rows) == 0:
        raise ValueError(f"距视觉估计 {ds.radius * 100:g} 厘米内没有对应雷达点，请换地标或核对配准")
    lidar = ds.xyz[rows]
    projected = [ds.project(i, lidar) for i in ids]
    err = np.stack([np.linalg.norm(p - target, axis=1) for (p, z), target in zip(projected, uv)])
    gap = np.linalg.norm(lidar[None] - pred[:, None], axis=2)
    score = (np.median(err, axis=0) / 4) ** 2 + (np.median(gap, axis=0) / ds.tol) ** 2
    score[np.any(np.stack([z <= 0 for p, z in projected]), axis=0)] = np.inf
    if not np.any(np.isfinite(score)):
        raise ValueError("候选表面位于某张照片的相机后侧，请核对是否同一物体")
    best = int(np.argmin(score))
    j = int(rows[best])
    base = float(pdist(ds.centres[ids]).max()) if len(ids) > 1 else 0.0
    gap_cm = gap[:, best] * 100
    errors = err[:, best]
    warnings = []
    if len(ids) == 1:
        warnings.append("只有一次人工选点，需在另一张照片独立点选同一细节")
    elif base < 0.20:
        warnings.append("相机位移不足 20 厘米，视角集中，建议横移后复拍")
    if np.max(errors) > 5:
        warnings.append("存在偏差超过 5 像素的观测，请检查标记是否落在同一细节")
    if np.max(gap_cm) > ds.tol * 100:
        warnings.append(f"有观测与雷达相差超过 {ds.tol * 100:g} 厘米，检查深度或遮挡")
    if any(s[2] > ds.jump or (s[3] is not None and s[3] < ds.qmin) for s in samples):
        warnings.append("选点附近有深度跳变或低置信区域，建议复查边缘")
    residuals = [
        dict(frame=int(i + 1), px=float(px), gap_cm=float(g)) for i, px, g in zip(ids, errors, gap_cm)
    ]
    return dict(
        xyz=ds.xyz[j].tolist(),
        lidar_row=j,
        scans=int(ds.support[j]) if ds.support is not None else None,
        used=len(ids),
        median_px=float(np.median(errors)),
        gap_cm=float(np.median(gap_cm)),
        baseline_m=base,
        warnings=warnings,
        residuals=residuals,
    )


def project_all(ds, xyz):
    rel = np.asarray(xyz) - ds.centres
    cam = np.einsum("nji,nj->ni", ds.rot, rel)
    ray = np.einsum("nij,nj->ni", ds.k, cam)
    with np.errstate(divide="ignore", invalid="ignore"):
        uv = ray[:, :2] / ray[:, 2:3]
    return uv, cam[:, 2]


def suggest(ds, views, frames=None):
    fitted = fit(ds, views)
    if fitted is None:
        raise ValueError("请先在照片上手工选一个地标")
    uv, z = project_all(ds, fitted["xyz"])
    margin = ds.step
    good = (
        ds.ok
        & (z > 0)
        & (uv[:, 0] >= margin)
        & (uv[:, 0] < ds.w - margin)
        & (uv[:, 1] >= margin)
        & (uv[:, 1] < ds.h - margin)
    )
    for v in views:
        good[v["frame"] - 1] = False
    if frames is not None:
        for f in frames:
            ds.frame_path(f)
        good &= np.isin(np.arange(1, ds.n + 1), frames)
    manual_ids = [v["frame"] - 1 for v in manual(views)]
    choices = {}
    for i in np.flatnonzero(good):
        try:
            _, depth, spread, q = ds.patch(i, uv[i], half=1)
        except ValueError:
            continue
        delta = abs(depth - z[i])
        if delta > ds.tol or spread > ds.jump or (q is not None and not q >= ds.qmin):
            continue
        baseline = float(np.min(np.linalg.norm(ds.centres[manual_ids] - ds.centres[i], axis=1)))
        choices[int(i)] = dict(
            frame=int(i + 1),
            uv=uv[i].tolist(),
            source="projection",
            state="pending",
            gap_cm=float(delta * 100),
            baseline_m=baseline,
            region=ds.regions[i],
        )
    # Put physically different views ahead of near-duplicates. A change in
    # image coordinates also separates views for a hand-held rotating camera.
    seen = list(manual_ids)
    selected = []
    while choices and (frames is not None or len(selected) < ds.review_views):

        def merit(i):
            dx = np.linalg.norm(ds.centres[seen] - ds.centres[i], axis=1)
            du = np.linalg.norm((uv[seen] - uv[i]) / [ds.w, ds.h], axis=1)
            diversity = np.min(np.minimum(dx, 1) + du)
            return float((0.05 + diversity) / (1 + choices[i]["gap_cm"] / (ds.tol * 100)))

        j = max(choices, key=merit)
        seen.append(j)
        selected.append(choices.pop(j))
    return dict(suggestions=selected, fit=fitted)


def reviewed(views, result, ds):
    if result is None or result["used"] < 2:
        raise ValueError("复核至少需要两张照片上的独立人工标记，仅接受自动投影不能增加独立观测")
    if any(v["state"] == "pending" for v in views):
        raise ValueError("请先接受、修正或拒绝所有待核对的建议")
    if any(v["gap_cm"] > 100 * ds.radius for v in result["residuals"]):
        raise ValueError("部分人工点超出了地标搜索范围，可能选中了不同物体，请纠正或拒绝这些点")
