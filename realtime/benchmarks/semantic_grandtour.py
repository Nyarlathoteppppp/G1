"""Natural-language goals on real robot data: LiDAR depth, own odometry, published LingBot-Navi weights.

    W=/home/user/work/semantic_memory/out
    python -I -m realtime.benchmarks.semantic_grandtour views MISSION $W      # odometry, map, patch depth (no torch)
    python -I -m realtime.benchmarks.semantic_grandtour features $W --weights CKPT --repo CLONE
    python -I -m realtime.benchmarks.semantic_grandtour memory $W             # incremental memory in recording order
    python -I -m realtime.benchmarks.semantic_grandtour encode $W --weights CKPT --repo CLONE
    python -I -m realtime.benchmarks.semantic_grandtour ask $W --weights CKPT --repo CLONE --int8
    python -I -m realtime.benchmarks.semantic_grandtour score $W              # against hand-marked boxes

The recording is GrandTour 2024-11-11-16-14-23 (ANYmal with an inverted MID-360, indoors in a car museum), not a G1.
"""
from __future__ import annotations

import argparse
import json
import os
import resource
import time
from pathlib import Path

import numpy as np

from realtime.geometry import inv, rotation_angle, transform

WINDOWS = (0.1, 0.5, 1.0, 2.0, 4.0)     # accumulation times compared for coverage [s]
QUERIES = [
    "orange racing car with the number 6 on its side",
    "black Range Rover off-road vehicle",
    "yellow car parked next to a black off-road vehicle",
    "red motorcycle",
    "enclosed motorcycle with a white, blue and green body",
    "white open-wheel race car on a metal floor plate",
    "yellow surveying tripod",
    "tall wheel with thin metal spokes",
    "silver Porsche sports car",
    "red bench",
    "refrigerator",
    "swimming pool",
]


def percentiles(ms) -> dict:
    a = np.asarray(ms, float)
    return dict(n=len(a), p50=round(float(np.percentile(a, 50)), 2), p95=round(float(np.percentile(a, 95)), 2),
                p99=round(float(np.percentile(a, 99)), 2), max=round(float(a.max()), 2), load=round(os.getloadavg()[0], 1))


# ---- stage 1: views and depth ---------------------------------------------------------------------
def make_views(a) -> None:
    import cv2

    from realtime import _core
    from realtime.runtime.core import RealtimeCore, CoreConfig
    from realtime.benchmarks.lio_grandtour import make_config
    from realtime.semantic_memory.depth import PointWindow, patch_depth, render_view
    from realtime.sensors.camera_utils import camera_motion
    from realtime.sensors.grandtour import GrandTourMission

    out = Path(a.work)
    (out / "views").mkdir(parents=True, exist_ok=True)
    mission = GrandTourMission(a.mission)
    lio = make_config(mission, [])
    lio.T_body_imu = T = inv(mission.T_imu("box_base"))
    corrections = []

    class Core(RealtimeCore):
        def apply_corrections(self, c):
            # The memory is rebuilt later in the same order, so corrections are logged in sequence.
            corrections.append(np.array(c))
            super().apply_corrections(c)

    core = Core(CoreConfig(lio=lio, T_body_imu=T, sensor_height=0.93))
    cam, stamps, imu = mission.camera(a.camera), mission.image_stamps(a.camera), mission.imu()
    window = PointWindow(seconds=max(WINDOWS) + a.after + 0.2, max_scans=80)
    k = i = 0
    pending, last_T, rows, coverage, t_depth, t_render, seen = [], None, [], [], [], [], {}

    def finish(frame: int, now: float) -> None:
        t = float(stamps[frame])
        m = camera_motion(core.lio, cam, t)
        if m is None:
            return
        image = mission.image(a.camera, frame, cam).image
        t0 = time.perf_counter()
        view = render_view(image, cam, m[0], t=t)
        t1 = time.perf_counter()
        d = patch_depth(window.around(t, a.before, a.after), view)
        t2 = time.perf_counter()
        t_render.append(1e3 * (t1 - t0)), t_depth.append(1e3 * (t2 - t1))
        coverage.append([patch_depth(window.around(t, w, 0.0), view).coverage for w in WINDOWS])
        n = len(rows)
        cv2.imwrite(str(out / "views" / f"{n:04d}.png"), view.image)
        T_mo = core.backend.T_map_odom
        seen[f"v{n}"] = transform(T_mo, d.seen).astype(np.float32)
        rows.append(dict(t=t, frame=frame, keyframe=core.backend.current_id, events=len(corrections), T_map_flu=T_mo @ view.T_ref_flu,
                         points=transform(T_mo, d.points.reshape(-1, 3).astype(float)).reshape(d.points.shape), depth=d.depth, valid=d.valid,
                         spread=d.spread, omega=np.linalg.norm(m[1])))

    begin = None
    for scan in mission.scans(a.start, a.stop):
        j = int(np.searchsorted(imu[:, 0], scan.t_end + 0.006))
        core.on_imu(imu[k:j])
        k = j
        r = core.on_scan(scan)
        if not r.lio.ok or not r.lio.levelled:
            continue
        begin = r.t if begin is None else begin
        T_oi = np.asarray(r.lio.T_world_imu)
        pts = transform(T_oi, core.lio.last_points_imu())
        window.add(r.t, np.delete(pts, core.local.dynamic_index, 0))
        core.background(r.t)
        while i < len(stamps) and stamps[i] < r.t:
            if stamps[i] > begin + 1.0:
                m = camera_motion(core.lio, cam, float(stamps[i]))
                if m is not None:
                    D = None if last_T is None else inv(last_T) @ m[0]
                    if D is None or np.linalg.norm(D[:3, 3]) > a.distance or rotation_angle(D[:3, :3]) > np.deg2rad(a.angle):
                        last_T = m[0]
                        pending.append(i)
            i += 1
        while pending and stamps[pending[0]] + a.after <= r.t:
            finish(pending.pop(0), r.t)
    state, esdf, origin = core.grid.snapshot()
    cloud = _core.voxel_filter(core.color.extract(min_hits=2)["xyz"].astype(np.float32), 0.05)
    pose = core.body_pose_map()
    np.savez(out / "map.npz", state=state, esdf=esdf, origin=origin, cell=core.grid.cell, cloud=cloud, ground=core.grid.ground, end_pose=pose,
             start_xy=np.array([k.T_map_imu[:3, 3] for k in core.backend.keyframes]))
    np.savez(out / "views.npz", **{key: np.array([r[key] for r in rows]) for key in rows[0]}, coverage=np.array(coverage))
    np.savez(out / "points.npz", **seen)                   # all LiDAR points in each view, some hundred MB
    np.savez(out / "corrections.npz", **{f"c{n:03d}": c for n, c in enumerate(corrections)})
    c = np.array(coverage)
    report = dict(views=len(rows), scans=core.scan_count, keyframes=len(core.backend.keyframes), loops=len(corrections),
                  coverage_median={str(w): round(float(np.median(c[:, n])), 3) for n, w in enumerate(WINDOWS)},
                  used_coverage=round(float(np.median([r["valid"].mean() for r in rows])), 3), depth_ms=percentiles(t_depth),
                  render_ms=percentiles(t_render))
    (out / "views.json").write_text(json.dumps(report))
    print(json.dumps(report))


# ---- stage 2: features ----------------------------------------------------------------------------
def coarse_first(n: int, stride: int = 4) -> list[int]:
    """Every 4th view, then the gaps, so that an interrupted run still covers the whole recording."""
    return [i for offset in (0, 2, 1, 3) for i in range(offset, n, stride)]


def make_features(a) -> None:
    import cv2
    import torch

    from realtime.semantic_memory.memory import to_bf16
    from realtime.vision.lingbot_global import LingBotGlobal

    torch.set_num_threads(a.threads)
    out = Path(a.work)
    model = LingBotGlobal(a.weights, a.repo)
    v = np.load(out / "views.npz")
    path = out / "features.npy"
    shape = (len(v["t"]), *v["valid"].shape[1:], 2560)
    done = out / "features.done"
    first = int(done.read_text()) if done.exists() and path.exists() else 0
    f = np.lib.format.open_memmap(path, "r+" if first else "w+", np.uint16, None if first else shape)
    ms = []
    order = coarse_first(shape[0])
    for k in range(first, shape[0] if a.limit is None else min(a.limit, shape[0])):
        n = order[k]
        t0 = time.perf_counter()
        f[n] = to_bf16(model.patch_features(cv2.imread(str(out / "views" / f"{n:04d}.png"))))
        ms.append(1e3 * (time.perf_counter() - t0))
        if k % 10 == 9 or k == shape[0] - 1:
            f.flush()
            done.write_text(str(k + 1))
            print(k + 1, "/", shape[0], percentiles(ms), flush=True)


# ---- stage 3: memory ------------------------------------------------------------------------------
def make_memory(a) -> None:
    from realtime.semantic_memory.memory import MemoryConfig, SpatialMemory, from_bf16

    out = Path(a.work)
    v = {k: x for k, x in np.load(out / "views.npz").items()}
    f = np.load(out / "features.npy", mmap_mode="r")
    corrections = [c for _, c in sorted(np.load(out / "corrections.npz").items())]
    m = SpatialMemory(MemoryConfig())
    ms, applied = [], 0
    ready = sorted(coarse_first(len(v["t"]))[:int((out / "features.done").read_text())])
    for n in ready:
        while applied < v["events"][n]:
            m.reanchor(list(corrections[applied]))
            applied += 1
        ok = v["valid"][n]
        t0 = time.perf_counter()
        m.update(float(v["t"][n]), v["points"][n][ok], from_bf16(np.asarray(f[n])[ok]), v["depth"][n][ok], int(v["keyframe"][n]))
        ms.append(1e3 * (time.perf_counter() - t0))
    for c in corrections[applied:]:
        m.reanchor(list(c))
    t0 = time.perf_counter()
    m.save(out / "memory_g1rt.npz", Path(a.work).name)
    x = m.write_model_input(out / "memory.npz")
    print(json.dumps(dict(views=len(ready), voxels=len(m), megabytes=round(m.nbytes / 1e6, 1), update_ms=percentiles(ms),
                          write_s=round(time.perf_counter() - t0, 2), bounds=[x.round(1).tolist() for x in (m.positions.min(0), m.positions.max(0))],
                          model_points=len(x.memory_xyz))))


# ---- stage 4: questions ---------------------------------------------------------------------------
def encode(a) -> None:
    import torch

    from realtime.semantic_memory.memory import SpatialMemory
    from realtime.vision.lingbot_global import LingBotGlobal

    torch.set_num_threads(a.threads)
    out = Path(a.work)
    model = LingBotGlobal(a.weights, a.repo)
    m = SpatialMemory.load(out / "memory_g1rt.npz")
    s = model.encode(m.model_input())
    model.save_encoded(out / "encoded.pt")
    row = dict(points=len(m), encode_s=round(s, 1), load=round(os.getloadavg()[0], 1), peak_rss_gb=round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1e6, 2))
    (out / "encode.json").write_text(json.dumps(row))
    print(json.dumps(row), flush=True)


def ask(a) -> None:
    import torch

    from realtime.vision.lingbot_global import LingBotGlobal

    torch.set_num_threads(a.threads)
    out = Path(a.work)
    model = LingBotGlobal(a.weights, a.repo, int8=a.int8)
    model.load_encoded(out / "encoded.pt")
    log = out / f"answers{'_int8' if a.int8 else ''}.jsonl"
    asked = {json.loads(line)["query"] for line in log.read_text().splitlines()} if log.exists() else set()
    for q in a.query or QUERIES:
        if q in asked:
            continue
        r = model.ground(q)
        row = dict(query=q, text=r.text, finish=r.finish_reason, centers=r.centers.round(3).tolist(), viewpoints=r.viewpoints.round(3).tolist(),
                   timing={k: round(v, 2) for k, v in r.timing.items()}, load=round(os.getloadavg()[0], 1),
                   peak_rss_gb=round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1e6, 2))
        with open(log, "a") as fh:
            fh.write(json.dumps(row) + "\n")
        print(json.dumps(row), flush=True)


# ---- stage 5: score -------------------------------------------------------------------------------
def score(a) -> None:
    """`truth.json`: {query: [[x0, x1, y0, y1, z0, z1], ...]}, boxes marked by hand in the map cloud; [] = not in the scene."""
    from realtime.semantic_memory.resolve import PointSight, ResolveConfig, Target, resolve

    out = Path(a.work)
    truth = json.loads((out / "truth.json").read_text())
    g = np.load(out / "map.npz")
    ground = float(np.nanmedian(g["ground"]))
    cfg = ResolveConfig(ground=ground)
    sight = PointSight(g["cloud"])
    start = g["end_pose"][:2, 3]
    for line in (out / f"answers{'_int8' if a.int8 else ''}.jsonl").read_text().splitlines():
        r = json.loads(line)
        boxes, c = np.array(truth.get(r["query"], []), float).reshape(-1, 6), np.array(r["centers"], float).reshape(-1, 3)
        row = dict(query=r["query"], answered=len(c), truth=len(boxes))
        if len(c) and len(boxes):
            lo, hi = boxes[:, ::2], boxes[:, 1::2]
            outside = np.linalg.norm(np.maximum(0, np.maximum(lo - c[:, None], c[:, None] - hi)), axis=2)
            centre = np.linalg.norm((lo + hi)[None, :, :2] / 2 - c[:, None, :2], axis=2)
            row |= dict(to_box_m=outside.min(1).round(2).tolist(), to_centre_xy_m=centre.min(1).round(2).tolist())
        t0 = time.perf_counter()
        z = resolve(1, [Target(p, sigma=0.3) for p in c], start, g["state"], g["esdf"], g["origin"], float(g["cell"]), cfg, sight)
        row |= dict(goal=z.status.value, position=None if z.position is None else np.round(z.position, 2).tolist(), note=z.note,
                    resolve_ms=round(1e3 * (time.perf_counter() - t0), 1))
        print(json.dumps(row, ensure_ascii=False))


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="stage", required=True)
    p = sub.add_parser("views")
    p.add_argument("mission")
    p.add_argument("work")
    p.add_argument("--camera", default="hdr_front")
    p.add_argument("--start", type=int, default=0)
    p.add_argument("--stop", type=int, default=None)
    p.add_argument("--distance", type=float, default=0.5, help="[m] between two views")
    p.add_argument("--angle", type=float, default=20.0, help="[deg]")
    p.add_argument("--before", type=float, default=2.0, help="points used before the exposure [s]")
    p.add_argument("--after", type=float, default=0.5, help="and after it; the memory runs that much behind")
    for name in ("features", "encode", "ask", "memory", "score"):
        p = sub.add_parser(name)
        p.add_argument("work")
        if name in ("features", "encode", "ask"):
            p.add_argument("--weights", required=True)
            p.add_argument("--repo", required=True)
            p.add_argument("--threads", type=int, default=2)
        if name == "features":
            p.add_argument("--limit", type=int, default=None, help="stop after this many views")
        if name in ("ask", "score"):
            p.add_argument("--int8", action="store_true", help="weight-only INT8 for the language layers")
        if name == "ask":
            p.add_argument("--query", action="append")
    a = ap.parse_args()
    dict(views=make_views, features=make_features, memory=make_memory, encode=encode, ask=ask, score=score)[a.stage](a)


if __name__ == "__main__":
    main()
