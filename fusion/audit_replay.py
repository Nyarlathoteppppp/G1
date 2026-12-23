"""Compare two recorded inference runs. Never drives a robot."""

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from edge_replay import read, summarise, write


def delta(base, other):
    if [r["frame"] for r in base] != [r["frame"] for r in other]:
        raise ValueError("两组回放帧号不同")

    def series(rows, key):
        return np.array([r["output"]["prediction"][key] for r in rows])

    a = series(base, "local_trajectory_ego")
    b = series(other, "local_trajectory_ego")
    if not (np.isfinite(a).all() and np.isfinite(b).all()):
        raise ValueError("轨迹中出现非有限点")
    distance = np.linalg.norm(a - b, axis=-1)

    def yaw(rows):
        return np.array([r["output"]["controller"]["target_heading_deg"] for r in rows])

    diff = np.abs((yaw(base) - yaw(other) + 180) % 360 - 180)
    return dict(
        frames=len(base),
        matched_actions=sum(u["advice"] == v["advice"] for u, v in zip(base, other)),
        max_slot_delta_m=float(distance.max()),
        p95_slot_delta_m=float(np.percentile(distance, 95)),
        median_delta_deg=float(np.median(diff)),
        max_delta_deg=float(diff.max()),
        max_delta_frame=base[int(np.argmax(diff))]["frame"],
        max_probability_difference=float(
            np.max(np.abs(series(base, "action_probabilities") - series(other, "action_probabilities")))
        ),
    )


def check_box(route, rows, box):
    """Check point samples, not swept volumes. This shape was present on the grid only."""
    lo, hi = np.asarray(box, dtype=float).reshape(2, 2)

    def distance(points):
        return np.linalg.norm(points - np.clip(points, lo, hi), axis=-1)

    radius = route["radius_mm"] / 1000
    planned = distance(np.array(route["path_m"])).min()
    hits = []
    dmin = []
    first = []
    for row in rows:
        data = row["output"]["prediction"]
        pose = data["current_pose_world"]
        world = (
            Rotation.from_quat(pose["rotation_xyzw"]).apply(data["local_trajectory_ego"])
            + pose["position"]
        )
        d = distance(world[:, :2])
        dmin.append(float(d.min()))
        first.append(float(d[0]))
        if d.min() < radius:
            hits.append(
                dict(
                    frame=row["frame"],
                    slots=(np.flatnonzero(d < radius) + 1).tolist(),
                    min_m=float(d.min()),
                    first_m=float(d[0]),
                )
            )
    return dict(
        metric="predicted discrete points to closed XY rectangle, no motion applied",
        rectangle_m=box,
        radius_m=radius,
        planned_nearest_m=float(planned),
        min_first_m=min(first),
        min_predicted_m=min(dmin),
        inside_first_count=int(np.count_nonzero(np.array(first) < radius)),
        frames_with_overlap=len(hits),
        slots_with_overlap=sum(len(t["slots"]) for t in hits),
        hits=hits,
    )


def audit(manifest, base, other):
    spec = read(manifest)
    models = [base, *other]
    stats = {}
    for folder in models:
        meta = read(folder / "summary.json")
        if meta["map_id"] != spec["map_id"]:
            raise ValueError("底图版本不一致")
        runs = {}
        for file in spec["routes"]:
            path = read(manifest.parent / file)
            name = path["scenario"]
            if name not in meta["scenarios"]:
                continue
            details = meta["scenarios"][name]
            if path["status"] != "candidate":
                if details["steps"] or details["status"] != path["status"]:
                    raise ValueError("无全局路线的情景不应产生局部预测")
                continue
            samples = read(folder / (Path(name).name + ".json"))
            if [s["frame"] for s in samples] != [r["frame"] for r in spec["observations"]]:
                raise ValueError("回放与清单帧号不同")
            for obs, row in zip(spec["observations"], samples):
                pred = row["output"]["prediction"]
                route = np.array(pred["global_trajectory_world"])
                if not np.allclose(route[:, :2], path["path_m"], atol=1e-6, rtol=0):
                    raise ValueError("送入的全局路径与栅格规划路径不一致")
                if not np.allclose(pred["current_pose_world"]["position"], obs["position"]):
                    raise ValueError("记录的世界坐标与清单位姿不一致")
            runs[name] = samples
        one = dict(
            pooled=summarise([r for vals in runs.values() for r in vals]),
            peak_rss_bytes=meta.get("peak_rss_bytes"),
            precision=meta.get("vision_dtype"),
            device=meta["device"],
            skipped={k: v["status"] for k, v in meta["scenarios"].items() if not v["steps"]},
        )
        if folder != base:
            one["versus_base"] = {
                name: delta(read(base / (Path(name).name + ".json")), v) for name, v in runs.items()
            }
        if "inspect" in runs and "detour" in runs:
            one["same_photos_two_routes"] = delta(runs["inspect"], runs["detour"])
            if "barrier_m" in spec:
                route = read(manifest.parent / "detour_route.json")
                one["simulation"] = check_box(route, runs["detour"], spec["barrier_m"])
        stats[folder.name] = one
    return stats


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("manifest", type=Path)
    p.add_argument("reference", type=Path)
    p.add_argument("comparisons", type=Path, nargs="*")
    p.add_argument("--out", type=Path, required=True)
    args = p.parse_args()
    info = audit(args.manifest, args.reference, args.comparisons)
    write(args.out, info)
    for name, r in info.items():
        print(
            name,
            json.dumps({k: r["pooled"].get(k) for k in ("steps", "median_ms", "p95_ms")}),
            r["skipped"],
        )
