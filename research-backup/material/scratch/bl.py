"""LingBot-Navi local planner: numerical agreement, latency, open-loop accuracy and a simulated run.

    python -m realtime.benchmarks.lingbot_local latency --backend torch:bf16 --threads 2 --mission M --save ref.npz
    python -m realtime.benchmarks.lingbot_local latency --backend onnx:fp32 --onnx DIR --threads 2 --mission M --reference ref.npz
    python -m realtime.benchmarks.lingbot_local prepare M --out scene.npz     # LiDAR odometry and obstacle points, once
    python -m realtime.benchmarks.lingbot_local openloop M --scene scene.npz --cache DIR --offsets 0 0.5 -0.5 --blind
    python -m realtime.benchmarks.lingbot_local sim office --backend torch:bf16 --max-time 60

Common options: --weights (output of fusion/prepare_local.py), --source (LingBot-Navi checkout). GrandTour is public data of
an ANYmal quadruped, the simulation renders flat colours; neither is a result of a Unitree G1.
"""
from __future__ import annotations

import argparse
import json
import os
import time
from pathlib import Path

import numpy as np

from realtime.geometry import inv, make, transform, yaw_of
from realtime.vision import lingbot_local as L


def make_backend(spec: str, a):
    kind, _, precision = spec.partition(":")
    if kind == "torch":
        return L.TorchBackend(a.weights, a.source, precision or "bf16", a.threads, (a.width, a.height))
    tokens = a.width * a.height // 1024
    stored = "fp32" if kind == "openvino" else precision      # OpenVINO converts the FP32 graph when it compiles it
    vision, head = Path(a.onnx) / f"vision_{a.width}x{a.height}_{stored}.onnx", Path(a.onnx) / f"head_{L.MAX_IMAGES}x{tokens}_fp32.onnx"
    if kind == "onnx":
        return L.OnnxBackend(str(vision), str(head), a.threads)
    if kind == "openvino":
        return OpenVinoBackend(str(vision), str(head), a.threads, precision)
    raise SystemExit(f"unknown backend {spec}")


class OpenVinoBackend(L.OnnxBackend):
    """Same graphs in OpenVINO, which uses AMX for BF16 on this processor. `hint` f32 or bf16."""

    def __init__(self, vision: str, head: str, threads: int, hint: str = "bf16"):
        import openvino as ov

        core = ov.Core()
        cfg = {"INFERENCE_NUM_THREADS": threads, "PERFORMANCE_HINT": "LATENCY", "INFERENCE_PRECISION_HINT": hint}
        self._v = core.compile_model(vision, "CPU", cfg)
        self._h = core.compile_model(head, "CPU", {**cfg, "INFERENCE_PRECISION_HINT": "f32"})

    def encode(self, pixels):
        return self._v([pixels])[0].copy()

    def head(self, route, features, metadata):
        n, total = len(metadata), L.MAX_IMAGES * len(features[0])
        x, m, pad = np.zeros((1, total, L.VISION_WIDTH), np.float32), np.zeros((1, total, 6), np.float32), np.ones((1, total), bool)
        x[0, :n], m[0, :n], pad[0, :n] = np.concatenate(features), metadata, False
        o = self._h([route[None], x, m, pad])
        return tuple(o[i][0].copy() for i in range(3))


class LazyBackend:
    """Loads and encodes an image only when a scored prediction needs it and keeps features on disk, so that several routes share them.
    The planner itself runs on empty images whose pose is already that of the virtual camera."""

    def __init__(self, backend, cache: str, view: str):
        self.b, self.dir, self.view = backend, Path(cache), view
        self.dir.mkdir(parents=True, exist_ok=True)
        self.key, self.load, self.scored = "", None, True

    def encode(self, pixels):
        return self.key, self.load

    def head(self, route, features, metadata):
        if not self.scored:
            return np.zeros((L.HORIZON, 3), np.float32), np.zeros((L.HORIZON, 3), np.float32), np.zeros(L.HORIZON, np.float32)
        full = []
        for key, load in features:
            f = self.dir / f"{key}.npy"
            if not f.exists():
                np.save(f, np.asarray(self.b.encode(L.patches(load())), np.float16))
            full.append(np.load(f).astype(np.float32))
        if isinstance(self.b, L.TorchBackend):
            import torch

            full = [torch.from_numpy(x) for x in full]
        return self.b.head(route, full, metadata)


def percentiles(x) -> dict:
    x = np.asarray(x, float)
    p = np.percentile(x, [50, 95, 99])
    return {"p50": round(float(p[0]), 1), "p95": round(float(p[1]), 1), "p99": round(float(p[2]), 1), "max": round(float(x.max()), 1), "n": len(x)}


# ---- GrandTour ------------------------------------------------------------------------------------
def prepare(a) -> None:
    """Runs our LiDAR-inertial odometry once and stores poses and obstacle points (levelled odometry frame)."""
    from realtime import _core
    from realtime.benchmarks.lio_grandtour import make_config
    from realtime.sensors.grandtour import GrandTourMission

    m = GrandTourMission(a.mission)
    lio, imu, k = _core.Lio(make_config(m, [])), m.imu(), 0
    t, T, pts, stamp = [], [], [], []
    for i, scan in enumerate(m.scans(0, a.stop)):
        j = np.searchsorted(imu[:, 0], scan.t_end + 0.006)
        lio.add_imu_batch(imu[k:j])
        k = j
        r = lio.process(scan.t0, scan.t_end, scan.xyz, scan.rel_time)
        if not r.levelled:
            continue
        P = np.asarray(r.T_world_imu)
        t.append(r.t)
        T.append(P)
        if i % 3 == 0:
            p = lio.last_points_imu()
            p = p[np.linalg.norm(p, axis=1) < 12][::3]
            pts.append(transform(P, p).astype(np.float32))
            stamp.append(np.full(len(pts[-1]), r.t))
    np.savez(a.out, t=np.array(t), T=np.array(T), points=np.concatenate(pts), stamp=np.concatenate(stamp))
    print(f"{len(t)} poses, {sum(map(len, pts))} points, path {np.linalg.norm(np.diff(np.array(T)[:, :3, 3], axis=0), axis=1).sum():.1f} m")


class Scene:
    """Recorded walk: camera poses, the path really taken and obstacles above the local ground."""

    def __init__(self, mission: str, scene: str, camera: str):
        from realtime.benchmarks.trajectory import interpolate_poses
        from realtime.sensors.grandtour import GrandTourMission

        self.m = GrandTourMission(mission)
        self.cam = self.m.camera(camera)
        z = np.load(scene)
        self.t, self.T, self.points, self.stamp = z["t"], z["T"], z["points"], z["stamp"]
        s = self.m.image_stamps(camera)
        self.index = np.flatnonzero((s > self.t[0] + 0.1) & (s < self.t[-1] - 0.1))
        self.stamps = s[self.index]
        self.poses = interpolate_poses(self.t, self.T, self.stamps) @ self.cam.T_imu_cam
        # Path of the camera with equal steps; standing still would give repeated points.
        p = self.T[:, :3, 3] + self.T[:, :3, :3] @ self.cam.T_imu_cam[:3, 3]
        keep, last = [0], 0
        for i in range(1, len(p)):
            if np.linalg.norm(p[i, :2] - p[last, :2]) >= 0.05:
                keep.append(i)
                last = i
        self.path, self.path_t = p[keep], self.t[keep]
        self.arc = np.r_[0, np.cumsum(np.linalg.norm(np.diff(self.path[:, :2], axis=0), axis=1))]

    def image(self, index: int) -> np.ndarray:
        import cv2

        return cv2.imread(str(self.m.root / "img" / self.cam.name / f"{index:06d}.jpeg"))

    def future(self, t: float, behind: float, ahead: float, step: float = 0.1) -> np.ndarray:
        s0 = np.interp(t, self.path_t, self.arc)
        s = np.arange(max(0, s0 - behind), min(self.arc[-1], s0 + ahead) + 1e-9, step)
        return np.column_stack([np.interp(s, self.arc, self.path[:, i]) for i in range(3)])

    def obstacles(self, t: float, centre: np.ndarray, camera_height: float):
        """Points seen within 6 s before and 4 s after t, 0.2 to 1.2 m above the ground, as a 2-D tree."""
        from scipy.spatial import cKDTree

        near = self.points[(np.abs(self.stamp - t - 1) < 5)]
        near = near[np.linalg.norm(near[:, :2] - centre[:2], axis=1) < 5]
        h = near[:, 2] - (centre[2] - camera_height)
        return cKDTree(near[(h > 0.2) & (h < 1.2), :2])


def replay(scene: Scene, planner: L.LingBotLocalPlanner, start: int, count: int, stride: int, offset: float = 0.0, blind: str = "",
           scored: int | None = None):
    """Feeds consecutive images. `offset` moves the part of the route in front of the robot sideways (left positive)."""
    planner.reset()
    for n in range(count):
        i = start + n * stride
        if i >= len(scene.index):
            return
        t, T = float(scene.stamps[i]), scene.poses[i]
        lazy = planner.backend if isinstance(planner.backend, LazyBackend) else None
        if lazy is not None:
            c = planner.cfg
            R = L.view_rotation(T[:3, :3], lazy.view == "pitched")

            def load(i=int(scene.index[i]), R_view=T[:3, :3].T @ R @ L.R_FLU_OPTICAL):
                if blind:
                    return np.zeros((c.height, c.width, 3), np.uint8)
                return L.virtual_view(scene.image(i), scene.cam, R_view, planner.K, (c.width, c.height))[0]
            lazy.key = f"{blind or f'{scene.cam.name}_{scene.index[i]:06d}'}_{c.width}x{c.height}_{c.hfov_deg:g}_{lazy.view}"
            lazy.load, lazy.scored = load, scored is None or n >= count - scored
            im, T = np.zeros((c.height, c.width, 3), np.uint8), make(R @ L.R_FLU_OPTICAL, T[:3, 3])
        else:
            im = scene.image(int(scene.index[i]))
        route = scene.future(t, 1.0, 5.0)[:, :2]
        if offset:
            route = shifted(route, T[:2, 3], offset)
        T_ob = make(np.eye(3), T[:3, 3])
        yaw = np.arctan2(T[1, 2], T[0, 2])
        T_ob[:2, :2] = [[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]]
        yield t, T, route, planner.predict(im, t, T_ob, route, T_odom_cam=T)


def shifted(route: np.ndarray, p: np.ndarray, offset: float, ramp: float = 1.0) -> np.ndarray:
    d = np.gradient(route, axis=0)
    d /= np.maximum(np.linalg.norm(d, axis=1, keepdims=True), 1e-9)
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(route, axis=0), axis=1))]
    s = s - s[int(np.argmin(np.linalg.norm(route - p, axis=1)))]
    return route + (offset * np.clip(s / ramp, 0, 1))[:, None] * np.column_stack([-d[:, 1], d[:, 0]])


def make_planner(a, scene: Scene) -> L.LingBotLocalPlanner:
    cfg = L.LingBotLocalConfig(width=a.width, height=a.height, hfov_deg=a.hfov, view=a.view, reference_period=a.reference_period, age_scale=a.age_scale)
    return L.LingBotLocalPlanner(make_backend(a.backend, a), scene.cam, make(L.R_FLU_OPTICAL), cfg)


def latency(a) -> None:
    load0 = os.getloadavg()[0]
    scene = Scene(a.mission, a.scene, a.camera)
    planner = make_planner(a, scene)
    be, cpu = planner.backend, {"vision": [], "head": []}
    for name, fn in (("vision", be.encode), ("head", be.head)):
        def timed(*x, _f=fn, _n=name):
            c = time.process_time()
            r = _f(*x)
            cpu[_n].append((time.process_time() - c) * 1e3)
            return r
        setattr(be, "encode" if name == "vision" else "head", timed)
    rows, xyz, act, arr = [], [], [], []
    for _, _, _, o in replay(scene, planner, a.start, a.count, a.stride):
        rows.append([o.ms[k] for k in ("preprocess", "vision", "head", "total")] + [len(o.image_ages)])
        xyz.append(o.points_view)
        act.append(o.actions)
        arr.append(o.arrival)
    r, w = np.array(rows), a.warmup
    xyz, act, arr = np.array(xyz), np.array(act), np.array(arr)
    out = {"backend": a.backend, "threads": a.threads, "size": [a.width, a.height], "images": int(r[:, 4].max()), "load_before_after": [round(load0, 1), round(os.getloadavg()[0], 1)]}
    for k, name in enumerate(("preprocess", "vision", "head", "total")):
        out[name + "_ms"] = percentiles(r[w:, k])
    # CPU seconds divided by the threads: what the stage would take on an idle machine with perfect scaling.
    out["vision_cpu_ms_per_thread"] = round(float(np.median(cpu["vision"][w:])) / a.threads, 1)
    out["head_cpu_ms_per_thread"] = round(float(np.median(cpu["head"][w:])) / a.threads, 1)
    if a.save:
        np.savez(a.save, xyz=xyz, act=act, arr=arr)
    if a.reference:
        z = np.load(a.reference)
        n = min(len(xyz), len(z["xyz"]))
        d = np.linalg.norm(xyz[:n] - z["xyz"][:n], axis=-1)
        out["deviation"] = {"steps": n, "max_mm": round(float(d.max()) * 1e3, 2), "p95_mm": round(float(np.percentile(d, 95)) * 1e3, 2), "rms_mm": round(float(np.sqrt((d ** 2).mean())) * 1e3, 2),
                            "first_action_equal": int((act[:n, 0].argmax(-1) == z["act"][:n, 0].argmax(-1)).sum()),
                            "all_actions_equal": round(float((act[:n].argmax(-1) == z["act"][:n].argmax(-1)).mean()), 4),
                            "arrival_max": round(float(np.abs(arr[:n] - z["arr"][:n]).max()), 4)}
    print(json.dumps(out))


def openloop(a) -> None:
    """How well the prediction follows the path really walked, and what happens when the route is shifted sideways."""
    scene = Scene(a.mission, a.scene, a.camera)
    planner = make_planner(a, scene)
    planner.backend = LazyBackend(planner.backend, a.cache, a.view)
    planner.cfg.view = "raw"
    # Short windows spread over the walk, only where the robot moves.
    speed = np.interp(scene.stamps, scene.path_t[1:], np.diff(scene.arc) / np.diff(scene.path_t))
    need = a.count * a.stride
    starts = [i for i in np.linspace(20, len(scene.index) - need - 80, a.windows).astype(int) if speed[i:i + need].min() > 0.15]
    result = []
    for offset in a.offsets:
        for blind in ["", "black"] if a.blind else [""]:
            rows = []
            for s in starts:
                for n, (t, T, route, o) in enumerate(replay(scene, planner, int(s), a.count, a.stride, offset, blind, a.evaluate)):
                    if n < a.count - a.evaluate:
                        continue       # history is still filling
                    truth = scene.future(t, 0.0, 2.5, 0.25)[1:11, :2]
                    if len(truth) < 10:
                        continue
                    ego = make(T[:3, :3] @ L.R_FLU_OPTICAL.T, T[:3, 3])
                    pred = transform(ego, o.points_view.astype(float))[:, :2]
                    window = route[np.linalg.norm(route - T[:2, 3], axis=1) < 3.2]
                    tree = scene.obstacles(t, T[:3, 3], a.camera_height)
                    k = slice(3, 10)           # 1 m and further: the first metre is the ramp of the shifted route
                    at_route = shifted(np.vstack([T[None, :2, 3], truth]), T[:2, 3], offset)[1:] if offset else truth
                    clear = [float(tree.query(x[k])[0].min()) if tree.n else 9.0 for x in (truth, at_route, pred)]
                    left = np.column_stack([-np.gradient(truth[:, 1]), np.gradient(truth[:, 0])])
                    left /= np.maximum(np.linalg.norm(left, axis=1, keepdims=True), 1e-9)
                    side = ((pred - truth) * left).sum(1)
                    rows.append([np.linalg.norm(pred - truth, axis=1).mean(), np.linalg.norm(pred[-1] - truth[-1]), L.path_deviation(pred, window).mean(), side[k].mean(),
                                 *clear, o.actions[0].argmax(), o.actions[0].max(), o.arrival[0], np.linalg.norm(o.points_view[-1, :2]), s])
            r = np.array(rows)
            hit = r[:, 5] < a.radius
            item = {"offset_m": offset, "images": blind or "real", "samples": len(r), "windows": len(starts), "ade_m": round(float(r[:, 0].mean()), 3), "fde_m": round(float(r[:, 1].mean()), 3),
                    "distance_to_given_route_m": round(float(r[:, 2].mean()), 3), "sideways_from_truth_m": round(float(r[:, 3].mean()), 3),
                    "clearance_below_radius": {"walked": round(float((r[:, 4] < a.radius).mean()), 3), "given_route": round(float(hit.mean()), 3), "predicted": round(float((r[:, 6] < a.radius).mean()), 3)},
                    "when_route_is_blocked": {"n": int(hit.sum()), "sideways_from_truth_m": round(float(r[hit, 3].mean()), 3) if hit.any() else None,
                                              "predicted_still_blocked": round(float((r[hit, 6] < a.radius).mean()), 3) if hit.any() else None},
                    "when_route_is_free": {"n": int((~hit).sum()), "sideways_from_truth_m": round(float(r[~hit, 3].mean()), 3) if (~hit).any() else None},
                    "first_action_left_right_forward": np.bincount(r[:, 7].astype(int), minlength=3).tolist(), "reach_m": round(float(r[:, 10].mean()), 2)}
            print(json.dumps(item), flush=True)
            result.append((offset, blind, r))
    if a.save:
        np.savez(a.save, **{f"{o}_{b or 'real'}": r for o, b, r in result})


def sim(a) -> None:
    from realtime.config import g1
    from realtime.simulation.closed_loop import ClosedLoop, RunConfig
    from realtime.simulation.world import SCENES

    run = RunConfig(a.seed, a.max_time, camera=a.sim_camera, camera_size=(a.width, a.height), camera_rate=5.0)
    pred = None
    if a.backend != "none":
        cam = (g1.forward_camera if a.sim_camera == "forward" else g1.factory_camera)(a.width, a.height)
        cfg = L.LingBotLocalConfig(width=a.width, height=a.height, hfov_deg=a.hfov, view=a.view, reference_period=a.reference_period)
        planner = L.LingBotLocalPlanner(make_backend(a.backend, a), cam, g1.T_BODY_IMU @ cam.T_imu_cam, cfg)
        pred = L.RealPredictor(planner, latency=a.latency, apply=not a.shadow, keep=3)
    s = ClosedLoop(SCENES[a.scene_name](), run, predictor=pred)
    rep = s.run()
    out = {k: rep[k] for k in ("scene", "seed", "success", "mode", "time_s", "path_m", "goal_distance_m", "collisions", "min_clearance_m")}
    if pred is not None and pred.log:
        d = np.array([x["deviation"] for x in pred.log])
        out["model"] = {"predictions": len(pred.log), "latency_ms": percentiles([x["delay"] * 1e3 for x in pred.log]), "distance_to_route_mean_m": round(float(d.mean()), 3),
                        "distance_to_route_end_p95_m": round(float(np.percentile(d[:, -1], 95)), 3), "applied": pred.apply,
                        "first_action_left_right_forward": np.bincount([int(x["actions"][0].argmax()) for x in pred.log], minlength=3).tolist(),
                        "arrival_over_half": int(sum(x["arrival"][0] > 0.5 for x in pred.log))}
        blocked = [s.world.clearance(s.to_world(q)) < 0.25 for x in pred.log for q in x["path"]]
        out["model"]["waypoints_closer_than_0.25m"] = round(float(np.mean(blocked)), 3)
        if a.save:
            np.savez(a.save, deviation=d, path=np.array([x["path"] for x in pred.log]), t=np.array([x["t"] for x in pred.log]),
                     delay=np.array([x["delay"] for x in pred.log]), images=np.array(pred.images), trace=np.array(s.trace), T_true_map=s.T_true_map)
    print(json.dumps(out, default=str))


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="op", required=True)
    base = argparse.ArgumentParser(add_help=False)
    base.add_argument("--weights", default=os.environ.get("LINGBOT_NAVI_WEIGHTS", ""))
    base.add_argument("--source", default=os.environ.get("LINGBOT_NAVI_SOURCE", ""))
    base.add_argument("--onnx", default="")
    base.add_argument("--backend", default="torch:bf16", help="torch:{bf16,fp32,int8}, onnx:{fp32,fp16,int8}, openvino:{bf16,f32}")
    base.add_argument("--threads", type=int, default=2)
    base.add_argument("--width", type=int, default=640)
    base.add_argument("--height", type=int, default=480)
    base.add_argument("--hfov", type=float, default=90.0)
    base.add_argument("--view", default="level", choices=["level", "pitched"])
    base.add_argument("--reference-period", type=float, default=0.6)
    base.add_argument("--age-scale", type=float, default=1.0)
    base.add_argument("--save", default=None)
    data = argparse.ArgumentParser(add_help=False)
    data.add_argument("mission")
    data.add_argument("--scene", required=True, help="output of the prepare command")
    data.add_argument("--camera", default="hdr_front")
    data.add_argument("--stride", type=int, default=2, help="use every n-th image (10 Hz source)")
    p = sub.add_parser("prepare")
    p.add_argument("mission")
    p.add_argument("--out", required=True)
    p.add_argument("--stop", type=int, default=None)
    p = sub.add_parser("latency", parents=[base, data])
    p.add_argument("--start", type=int, default=600)
    p.add_argument("--count", type=int, default=110)
    p.add_argument("--warmup", type=int, default=10)
    p.add_argument("--reference", default=None, help="outputs saved by the reference configuration")
    p = sub.add_parser("openloop", parents=[base, data])
    p.add_argument("--windows", type=int, default=30)
    p.add_argument("--count", type=int, default=16, help="images per window")
    p.add_argument("--evaluate", type=int, default=3, help="scored images at the end of each window")
    p.add_argument("--offsets", type=float, nargs="+", default=[0.0, 0.5, -0.5])
    p.add_argument("--cache", required=True, help="directory for image features")
    p.add_argument("--blind", action="store_true", help="repeat everything with black images")
    p.add_argument("--radius", type=float, default=0.30)
    p.add_argument("--camera-height", type=float, default=0.75, help="camera above the ground [m]")
    p = sub.add_parser("sim", parents=[base])
    p.add_argument("scene_name")
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--max-time", type=float, default=60.0)
    p.add_argument("--sim-camera", default="forward", choices=["forward", "factory"])
    p.add_argument("--latency", default="measured", choices=["measured", "draw"])
    p.add_argument("--shadow", action="store_true", help="run the model but do not hand its paths to the navigator")
    a = ap.parse_args()
    {"prepare": prepare, "latency": latency, "openloop": openloop, "sim": sim}[a.op](a)


if __name__ == "__main__":
    main()
