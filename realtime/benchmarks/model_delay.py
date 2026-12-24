"""How to use a slow learned planner in closed loop. Simulation, lockstep, no real time involved.

    python -I -m realtime.benchmarks.model_delay office --usage hold --usage reference --delay 0.2 --delay 0.7 --runs 8 --jobs 4

The learned planner answers `delay` seconds after the image was taken and starts the next inference right afterwards.
Its paths are used in different ways; odometry, map, route, safety gate and robot are always the same:

    none        lidar planner alone
    hold        the first waypoints become one velocity command that is held until the next answer (ViNT, NoMaD style)
    arrival     the path is followed as if it started where the robot is when the answer arrives
    reanchored  the path is followed from where the image was taken
    checked     like reanchored, but the robot stops when the path is too old, left behind or blocked in the lidar map
    reference   the lidar planner drives, the checked path is a preference of low weight (what the robot really runs)

Models: `oracle` follows the route with a random sideways error, `lingbot` is the released network on rendered images
(needs LINGBOT_NAVI_ONNX, a directory written by `vision/export_onnx.py`).
"""
from __future__ import annotations

import argparse
import json
import math
import multiprocessing as mp
import os
from pathlib import Path

import numpy as np

from realtime.benchmarks.closed_loop_batch import start_poses
from realtime.config import g1
from realtime.geometry import inv, transform
from realtime.navigation.navigator import LocalNavigator, Mode, NavOutput
from realtime.navigation.reanchor import reanchor
from realtime.simulation.world import SCENES

USAGES = ("none", "hold", "arrival", "reanchored", "checked", "reference")
TUNED = {"hold": 1.0, "arrival": 1.0, "reanchored": 0.6, "checked": 0.4}      # most arrivals, then fewest contacts, then time at 0.7 s; starts 100-105 [m]


class ModelFollower(LocalNavigator):
    """Pure pursuit on the learned path. For comparison only, the robot never runs this."""

    hold_time = 2.5          # without a new answer the robot stops after this time [s]

    def __init__(self, config, usage: str, lookahead: float = 0.6):
        super().__init__(config)
        self.usage, self.lookahead = usage, lookahead
        self._seen, self._since, self._path, self._twist = None, -np.inf, None, np.zeros(3)

    def pursue(self, path: np.ndarray, limit: float) -> np.ndarray:
        """Velocity towards a point ahead on a path given in the body frame."""
        a, d = path[:-1], np.diff(path, axis=0)
        length = np.linalg.norm(d, axis=1)
        u = np.clip(-(a * d).sum(1) / np.maximum(length ** 2, 1e-9), 0, 1)
        k = int(np.argmin(np.linalg.norm(a + u[:, None] * d, axis=1)))
        arc = np.r_[0.0, np.cumsum(length)]
        at = arc[k] + u[k] * length[k]
        if arc[-1] - at < 0.1:
            return np.zeros(3)
        s = min(at + self.lookahead, arc[-1])
        x, y = np.interp(s, arc, path[:, 0]), np.interp(s, arc, path[:, 1])
        angle = math.atan2(y, x)
        turn = float(np.clip(2 * limit * math.sin(angle) / self.lookahead if abs(angle) < math.pi / 2 else math.copysign(9.0, angle),
                             -self.cfg.max_yaw_rate, self.cfg.max_yaw_rate))
        return np.array([limit * max(0.0, math.cos(angle)) ** 2 if abs(angle) < 1.0 else 0.0, 0.0, turn])

    def step(self, now, local, T_odom_body, velocity, observation_age, prediction=None, released=None, free=True) -> NavOutput:
        c, p = self.cfg, prediction
        out = NavOutput(np.zeros(3), self.mode, observation_age=observation_age)
        if self.goal is None or self.mode in (Mode.IDLE, Mode.ARRIVED, Mode.FAILED):
            return out
        goal = transform(inv(self.guidance.T_map_odom), np.array([[*self.goal.position, 0.0]]))[0, :2]
        distance = float(np.linalg.norm(goal - T_odom_body[:2, 3]))
        if distance < c.goal_radius:
            self.mode = out.mode = Mode.ARRIVED
            return out
        limit = c.max_speed if distance > 1.0 else min(c.max_speed, max(c.final_speed, 0.6 * distance))
        if p is None or p.goal_id != self.goal.id:
            return out
        body = np.vstack([np.zeros(2), p.points_body[:, :2]])
        if p is not self._seen:
            self._seen, self._since, self._twist = p, now, self.pursue(body, limit)
            self._path = transform(T_odom_body, np.column_stack([body, np.zeros(len(body))]))[:, :2]
        if self.usage == "hold":
            out.command = self._twist if now - self._since < self.hold_time else np.zeros(3)
            return out
        if self.usage == "arrival":
            path = self._path
        elif self.usage == "reanchored":
            path = np.vstack([p.T_odom_body[:2, 3], p.points_odom[:, :2]])
        else:
            cell, origin, esdf = local.config.cell, local.grid_origin, local.esdf

            def clearance_at(q):
                ij = np.floor((q - origin) / cell).astype(int)
                ok = (ij >= 0).all(1) & (ij[:, 0] < esdf.shape[1]) & (ij[:, 1] < esdf.shape[0])
                d = np.zeros(len(q))
                d[ok] = esdf[ij[ok, 1], ij[ok, 0]]
                return d

            out.prior = reanchor(p, now, T_odom_body[:2, 3], self.goal.id, clearance_at, c.reanchor)
            path = out.prior.path
        if path is not None and now - self._since < self.hold_time:
            q = np.column_stack([path, np.full(len(path), T_odom_body[2, 3])])
            out.command = self.pursue(transform(inv(T_odom_body), q)[:, :2], limit)
        return out


def _predictor(model: str, noise: float, threads: int):
    from realtime.vision.lingbot_local import LingBotLocalPlanner, OnnxBackend, OpenVinoBackend, OracleConfig, OraclePredictor, RealPredictor

    if model == "oracle":
        return OraclePredictor(OracleConfig(noise=noise)), None
    d = Path(os.environ["LINGBOT_NAVI_ONNX"])
    graphs = [str(d / f) for f in ("vision_640x480_fp32.onnx", "head_6x300_fp32.onnx")]
    try:
        backend = OpenVinoBackend(*graphs, threads)
    except ImportError:
        backend = OnnxBackend(*graphs, threads)
    cam = g1.forward_camera(640, 480)
    return RealPredictor(LingBotLocalPlanner(backend, cam, g1.T_BODY_IMU @ cam.T_imu_cam), latency="draw"), cam


def one(job: tuple) -> dict:
    scene, usage, delay, seed, start, model, noise, lookahead, max_time, threads, out = job
    from realtime.simulation.closed_loop import ClosedLoop, Latency, RunConfig

    world = SCENES[scene]()
    world.start = start
    predictor, cam = (None, None) if usage == "none" else _predictor(model, noise, threads)
    run = RunConfig(seed, max_time, Latency(model=(delay, 0.05 * delay)), camera="forward" if cam is not None else "",
                    camera_size=(640, 480) if cam is not None else (320, 240))
    sim = ClosedLoop(world, run, predictor=predictor)
    front = sim.core.front
    if usage not in ("none", "reference"):
        front.nav = ModelFollower(front.nav.cfg, usage, lookahead)
    off_route, cut, age, usable = [], [], [], []
    guard, plan = front.guard, front.plan

    def watch_guard(now, **kw):
        s = guard(now, **kw)
        n = front.last_nav
        if n is not None and s.state.value == "active" and n.command[0] > 0.1:
            cut.append(s.command[0] < 0.5 * n.command[0])
        return s

    def watch_plan(now):
        n = plan(now)
        p, route = sim.core.body_pose_map(), sim.core.nav.path
        if n is not None and p is not None and route is not None and len(route) > 1 and n.mode.value in ("goto", "waiting", "recovery"):
            a, d = route[:-1], np.diff(route, axis=0)
            u = np.clip(((p[:2, 3] - a) * d).sum(1) / np.maximum((d ** 2).sum(1), 1e-9), 0, 1)
            off_route.append(float(np.linalg.norm(a + u[:, None] * d - p[:2, 3], axis=1).min()))
        if front.prediction is not None:
            age.append(now - front.prediction.t_obs)
        if n is not None and n.prior is not None:
            usable.append(n.prior.reason == "ok")
        return n
    front.guard, front.plan = watch_guard, watch_plan
    r = sim.run()
    trace = np.array(sim.trace)
    moving = trace[:, 0] > 6.0
    follows = usage not in ("none", "reference")
    keys = ("success", "mode", "time_s", "path_m", "goal_distance_m", "collisions", "fallen", "min_clearance_m", "min_pedestrian_gap_m", "wall_s")
    row = {"scene": scene, "usage": usage, "model": "" if usage == "none" else model, "delay": delay, "lookahead": lookahead if follows else None, "seed": seed, "start": start, **{k: r[k] for k in keys},
           "turn_rms": round(float(np.sqrt((trace[moving, 9] ** 2).mean())), 3) if moving.any() else None,
           "off_route_mean_m": round(float(np.mean(off_route)), 3) if off_route else None,
           "gate_cut": round(float(np.mean(cut)), 3) if cut else None,
           "prediction_age_s_p50_max": [round(float(v), 2) for v in (np.median(age), max(age))] if age else None,
           "usable": round(float(np.mean(usable)), 3) if usable else None}
    if out:
        np.savez_compressed(Path(out, f"{scene}_{usage}_{delay}_{lookahead}_{seed}.npz"), trace=trace, start=start)
    return row


def summary(rows: list[dict], longest: float = 120.0) -> list[dict]:
    """`arrived` is without any contact, `reached_goal` with or without. In `time_s_p50_all` a run that failed counts as the
    `longest` one, otherwise a usage that gives up in the difficult cases would look faster. A contact is the robot's doing if
    it moved towards the person during the last half second, see `G1Robot`."""
    out = []
    def kind(r):
        return r["scene"], r["model"], r["delay"], USAGES.index(r["usage"]), r["lookahead"] or 0.0
    for key in sorted({kind(r) for r in rows}):
        g = [r for r in rows if kind(r) == key]
        ok = [r for r in g if r["success"]]

        def of(name, f, rows_=g):
            v = [r[name] for r in rows_ if r[name] is not None]
            return round(float(f(v)), 3) if v else None
        into = [k["approach"] > 0.1 for r in g for k in r["collisions"]]
        out.append({"scene": key[0], "model": key[1], "delay": key[2], "usage": USAGES[key[3]], "lookahead": key[4], "runs": len(g), "arrived": len(ok), "reached_goal": sum(r["mode"] == "arrived" for r in g),
                    "contact_runs": sum(bool(r["collisions"]) for r in g), "robot_walked_into": sum(into), "walked_into_robot": len(into) - sum(into), "fallen": sum(r["fallen"] for r in g), "out_of_time": sum(r["mode"] not in ("arrived", "failed") and not r["fallen"] for r in g),
                    "time_s_p50": of("time_s", np.median, ok), "time_s_p50_all": round(float(np.median([r["time_s"] if r["success"] else longest for r in g])), 3),
                    "min_clearance_p50": of("min_clearance_m", np.median),
                    "min_clearance_min": of("min_clearance_m", min), "pedestrian_gap_min": of("min_pedestrian_gap_m", min), "off_route_m": of("off_route_mean_m", np.mean),
                    "turn_rms": of("turn_rms", np.mean), "gate_cut": of("gate_cut", np.mean), "usable": of("usable", np.mean)})
    return out


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scene", choices=sorted(SCENES))
    ap.add_argument("--usage", action="append", choices=USAGES)
    ap.add_argument("--delay", action="append", type=float, help="seconds from exposure to answer; repeat for several")
    ap.add_argument("--runs", type=int, default=8, help="random start poses")
    ap.add_argument("--first", type=int, default=0)
    ap.add_argument("--model", default="oracle", choices=["oracle", "lingbot"])
    ap.add_argument("--noise", type=float, default=0.3, help="sideways error of the oracle at the end of its 2.5 m path, standard deviation [m]")
    ap.add_argument("--lookahead", action="append", type=float, help="of the path followers [m]; repeat for several, or USAGE's own with --tuned")
    ap.add_argument("--tuned", action="store_true", help="use the best lookahead found for every usage")
    ap.add_argument("--max-time", type=float, default=120.0)
    ap.add_argument("--jobs", type=int, default=2)
    ap.add_argument("--threads", type=int, default=1, help="of the network, per run")
    ap.add_argument("--out", help="directory for the traces")
    ap.add_argument("--log", help="append one JSON line per run; finished runs in it are not repeated")
    a = ap.parse_args(argv)
    if a.out:
        Path(a.out).mkdir(parents=True, exist_ok=True)
    rows = [json.loads(x) for x in open(a.log)] if a.log and Path(a.log).exists() else []
    done = {(r["scene"], r["usage"], r["model"], r["delay"], r["lookahead"], r["seed"]) for r in rows}
    jobs = []
    for k, start in enumerate(start_poses(a.scene, a.first + a.runs)[a.first:], a.first):
        for usage in a.usage or USAGES:
            follows = usage not in ("none", "reference")
            for delay in [0.0] if usage == "none" else a.delay or [0.2, 0.7, 1.2]:
                for ahead in [None] if not follows else [TUNED[usage]] if a.tuned else a.lookahead or [0.6]:
                    if (a.scene, usage, "" if usage == "none" else a.model, delay, ahead, k) not in done:
                        jobs.append((a.scene, usage, delay, k, start, a.model, a.noise, ahead, a.max_time, a.threads, a.out))
    if jobs:
        with mp.get_context("spawn").Pool(a.jobs, maxtasksperchild=4) as pool:
            for r in pool.imap_unordered(one, jobs):
                rows.append(r)
                print(json.dumps(r, ensure_ascii=False), flush=True)
                if a.log:
                    with open(a.log, "a") as f:
                        f.write(json.dumps(r, ensure_ascii=False) + "\n")
    print("summary")
    for s in summary(rows, a.max_time):
        print(json.dumps(s, ensure_ascii=False))


if __name__ == "__main__":
    main()
