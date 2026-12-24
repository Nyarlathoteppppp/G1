"""The simulated G1 as a process of its own, paced by the wall clock.

It speaks the same shared-memory channels as `g1_adapter`, so the control and mapping processes cannot tell the
difference, and every delay in a run is a real delay of this computer. With `mission` it also plays the operator:
it gives the goal of the scene, arms the robot and compares the result with the ground truth.

Everything reported here is simulation.
"""
from __future__ import annotations

import json
import queue
import threading
import time
from collections import deque

import numpy as np

from realtime.config import g1
from realtime.geometry import inv, transform, yaw_of
from realtime.runtime import contract
from realtime.runtime.latency import LatencyRecorder
from realtime.runtime.links import Link, ask
from realtime.runtime.messages import Guidance, Report, ScanPacket
from realtime.sensors.camera_file import named_camera

from .robot import G1Robot
from .sensors import ImuModel, Mid360, PoseHistory, SimCamera, SimDepth, mounted_off
from .world import SCENES


class LiveRobot:
    def __init__(self, scene: str, seed: int = 0, camera: str = "", camera_size: tuple = (320, 240), camera_rate: float = 5.0, mission: bool = True, find: str = "",
                 depth: bool = False, command_delay: float = 0.045, command_duration: float = 0.4, prefix: str = "sim_"):
        if prefix == contract.PREFIX:
            raise ValueError("a simulation must not use the channels of the real robot")       # it replaces the sensors and arms by itself
        self.world = SCENES[scene]()
        self.robot = G1Robot(self.world)
        self.prefix, self.mission, self.find = prefix, mission, find
        self.delay, self.duration = command_delay, command_duration
        self.imu_ring, self.scan_ring = contract.ring(contract.IMU, True, prefix), contract.ring(contract.SCAN, True, prefix)
        self.robot_slot = contract.slot(contract.ROBOT, True, prefix=prefix)
        self.command, self.odom, self.report, self.guidance = (Link(n, k, prefix) for n, k in (
            (contract.COMMAND, "slot"), (contract.ODOM, "ring"), (contract.REPORT, "slot"), (contract.GUIDANCE, "slot")))
        self.imu, self.lidar = ImuModel(np.random.default_rng(seed + 2)), Mid360(np.random.default_rng(seed + 1))
        self.joint_offset = np.random.default_rng(seed + 4).normal(0, 0.01, 12)
        self.camera = None
        if camera:
            model = named_camera(camera, camera_size)
            self.camera, self.camera_period = SimCamera(model, np.random.default_rng(seed + 3)), 1.0 / camera_rate
            self.image_slot = contract.slot(contract.IMAGE.format(0), True, 3 * model.width * model.height, prefix)
        self.depth = None
        if depth:
            model, g = g1.depth_camera(), np.random.default_rng(seed + 5)
            self.depth, self.depth_period = SimDepth(model, g, mounted_off(model.T_imu_cam, g)), 1 / 15
            self.near_slot = contract.slot(contract.NEAR, True, prefix=prefix)
        # Rays are cast in a thread per sensor with a scene each, so that the physics keeps its pace.
        self._workers = [0] + [1] * (self.camera is not None) + [2] * depth
        self._jobs = [queue.Queue(1) for _ in range(3)]
        self._scenes = {k: self.world.scene() for k in self._workers}
        self.history = PoseHistory()
        self.lat = LatencyRecorder()
        self.stop = threading.Event()
        self.t0 = 0.0                    # host time at simulated time zero
        self._pending: deque = deque()
        self._executed = (np.zeros(3), -np.inf)
        self.T_true_map: np.ndarray | None = None
        self.errors: list = []
        self.trace: list = []
        self.events: list = []
        self.min_clearance = self.min_walker = np.inf
        self.sessions = 0
        self._truth: deque = deque(maxlen=1200)    # (t, R, p) for the comparison with the odometry
        self.goal_sent = self.armed = False
        self.final: dict | None = None

    # ---- sensors, each in its own thread ------------------------------------------------------
    def _work(self, k: int) -> None:
        while not self.stop.is_set():
            try:
                kind, t, history, walkers = self._jobs[k].get(timeout=0.1)
            except queue.Empty:
                continue
            scene, ids = self._scenes[k]
            for i, p in zip(ids, walkers):
                scene.move(i, p)
            if kind == "scan":
                s = self.lidar.scan(scene, history, t)
                contract.write_scan(self.scan_ring, s.xyz, s.rel_time, self.t0 + s.t0, self.t0 + s.t_end, time.monotonic())
                self.lat.add("sim_scan_delay", (time.monotonic() - self.t0 - t) * 1e3)
            elif kind == "depth":
                points, lens = self.depth.capture(scene, history, t)
                self.near_slot.write(points, t=self.t0 + t, lens=lens.tolist(), arrival=time.monotonic(), camera=self.depth.model.name)
            else:
                image, _ = self.camera.capture(scene, history, t)
                self.image_slot.write(image, t=self.t0 + self.camera.stamp(t), exposure=0.0, brightness=0.0, camera="forward")

    def _submit(self, k: int, kind: str, t: float) -> None:
        h = PoseHistory()
        h._t, h._p, h._q = self.history._t.copy(), self.history._p.copy(), self.history._q.copy()
        walkers = [np.array([*w.position(), w.height / 2], np.float32) for w in self.world.walkers]
        try:
            self._jobs[k].put_nowait((kind, t, h, walkers))
        except queue.Full:
            self.lat.count("sim_dropped_" + kind)

    # ---- physics ------------------------------------------------------------------------------
    def _commands(self, now: float) -> None:
        m = self.command.read()
        if m is not None:
            h, v = m
            if h.get("state") == "active":
                self._pending.append((now + self.delay, np.array(v)))
                self.lat.add("command_transport", (now - h["t"]) * 1e3)
        while self._pending and self._pending[0][0] <= now:
            self._executed = (self._pending.popleft()[1], now)
        v, t = self._executed
        self.robot.command = v if now - t < self.duration else np.zeros(3)      # robot-side watchdog

    def run(self, duration: float) -> dict:
        threads = [threading.Thread(target=self._work, args=(k,), daemon=True) for k in self._workers]
        if self.mission:
            threads.append(threading.Thread(target=self._operate, daemon=True))
        for t in threads:
            t.start()
        r, imu_sum, n = self.robot, np.zeros(6), 0
        self.t0 = time.monotonic() - r.t
        next_scan, next_image, next_depth = 0.2, 0.33, 0.34
        while not self.stop.is_set() and r.t < duration and not r.fallen:
            now = time.monotonic()
            lag = now - self.t0 - r.t
            if lag < 0.0025:
                time.sleep(0.0025 - lag)
                continue
            if r._n % 8 == 0:
                self.lat.add("sim_lag", lag * 1e3)
                self._commands(now)
            r.step()
            t = r.t
            self.history.add(t, *r.imu_pose())
            imu_sum += r.imu_reading()
            n += 1
            if n == 2:
                stamp = self.t0 + t - r.dt / 2 + g1.IMU_STAMP_DELAY       # stamped late, like the real one
                self.imu_ring.write(np.array([[stamp, *self.imu.measure(imu_sum / 2)]]), time.monotonic())
                imu_sum[:], n = 0, 0
            if r._n % 4 == 0:
                q = np.zeros(29, np.float32)
                q[:12] = r.leg_angles() + self.joint_offset
                self.robot_slot.write(q, **contract.header(contract.RobotState(t=self.t0 + t, fsm_id=500, remote_t=self.t0 + t)))
                self._truth.append((t, *r.imu_pose()))
            if t >= next_scan:
                next_scan += self.lidar.period
                self._submit(0, "scan", t)
            if self.camera is not None and t >= next_image:
                next_image += self.camera_period
                self._submit(1, "image", t - 0.004)
            if self.depth is not None and t >= next_depth:
                next_depth += self.depth_period
                self._submit(2, "depth", t - 0.004)
            if r._n % 20 == 0:
                p = r.pose()
                self.min_clearance = min(self.min_clearance, self.world.clearance(p))
                for w in self.world.walkers:
                    self.min_walker = min(self.min_walker, float(np.linalg.norm(w.position() - p[:2])) - w.radius)
                self.trace.append((t, *p, *r.velocity(), *r.command))
        self.stop.set()
        for t in threads:
            t.join(2.0)
        return self.result()

    # ---- operator and referee -----------------------------------------------------------------
    def _true_pose(self, t: float) -> np.ndarray | None:
        rows = [x for x in list(self._truth) if abs(x[0] - t) < 0.011]
        if len(rows) < 2:
            return None
        a, b = sorted(rows, key=lambda x: abs(x[0] - t))[:2]
        u = (t - a[0]) / (b[0] - a[0])
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = a[1], a[2] + u * (b[2] - a[2])
        return T

    def _operate(self) -> None:
        """Gives the goal in map coordinates and arms once, and once more after every restart of the control process, as a
        person would have to."""
        session, mode, safety, arrived = None, None, None, None
        next_arm, next_look, T_true_odom, T_map_odom = 0.0, 0.0, None, None
        while not self.stop.wait(0.005):
            now = time.monotonic()
            m = self.odom.read()
            if m is not None:
                p = ScanPacket.read(m[1])
                G = self._true_pose(p.t - self.t0)
                if G is not None:
                    if p.session != session:
                        session, self.armed, T_map_odom = p.session, False, None
                        T_true_odom = G @ inv(p.T_odom_imu)
                        self.sessions += 1
                        next_arm = now + (3.0 if self.sessions > 1 else 0.0)
                    self.errors.append((p.t - self.t0, float(np.linalg.norm((T_true_odom @ p.T_odom_imu)[:3, 3] - G[:3, 3]))))
            m = self.guidance.read()
            if m is not None:
                g = Guidance.read(m[1])
                if g.session == session and (g.localised or self.find):
                    if T_map_odom is None:
                        T = T_true_odom @ inv(g.T_map_odom)
                        if self.T_true_map is None:
                            self.T_true_map = T
                        else:                        # found itself again in the map of the session before
                            d = np.linalg.norm((inv(self.T_true_map) @ T)[:3, 3])
                            self.events.append((round(now - self.t0, 2), f"localised in the old map, off by {100 * d:.1f} cm"))
                        self.goal_sent = False
                    T_map_odom = g.T_map_odom
            try:
                if T_map_odom is not None and not self.goal_sent and self.find:
                    self.goal_sent = bool(ask("mapping", {"do": "find", "phrase": self.find}, 1.0, self.prefix).get("ok"))
                    self.events.append((round(now - self.t0, 2), f"asked for {self.find}"))
                elif T_map_odom is not None and not self.goal_sent and self.world.goal is not None:
                    g = self.world.goal
                    x, y = transform(inv(self.T_true_map), np.array([[g[0], g[1], 0.0]]))[0, :2]
                    yaw = None if g[2] is None else float(g[2] - yaw_of(self.T_true_map))
                    self.goal_sent = bool(ask("mapping", {"do": "goto", "x": float(x), "y": float(y), "yaw": yaw}, 1.0, self.prefix).get("ok"))
                    self.events.append((round(now - self.t0, 2), "goal sent"))
                if self.goal_sent and not self.armed and now > next_arm:
                    next_arm = now + 0.3
                    self.armed = bool(ask("control", {"do": "arm"}, 1.0, self.prefix).get("ok"))
                    if self.armed:
                        self.events.append((round(now - self.t0, 2), "armed by the operator"))
            except OSError:                          # the process is not there (yet)
                pass
            m = self.report.read()
            if m is not None:
                r = Report.read(m[1])
                if (r.mode, r.safety) != (mode, safety):
                    mode, safety = r.mode, r.safety
                    self.events.append((round(now - self.t0, 2), f"{mode} / {safety} {','.join(r.reasons)} {r.note}".strip()))
                if self.find:                        # the walk may end long before the search
                    if self.goal_sent and now > next_look and arrived is None:
                        next_look = now + 0.5
                        try:
                            s = ask("mapping", {"do": "status"}, 1.0, self.prefix).get("search")
                        except OSError:
                            continue
                        if s is not None and s["state"] in ("found", "unconfirmed", "not_found", "cancelled"):
                            arrived = now
                            self.final = {"mode": "arrived" if s["state"] == "found" else "failed", "time_s": round(now - self.t0, 1), "search": s}
                elif mode in ("arrived", "failed") and arrived is None:
                    arrived = now
                    self.final = {"mode": mode, "time_s": round(now - self.t0, 1)}
            if arrived is not None and now - arrived > 1.0:
                self.stop.set()

    def result(self) -> dict:
        p, goal = self.robot.pose(), next((i.center for i in self.world.items if i.label == self.find), None) if self.find else self.world.goal
        d = None if goal is None else float(np.linalg.norm(p[:2] - np.asarray(goal[:2], float)))
        good = self.final is not None and self.final["mode"] == "arrived" and not self.robot.collisions and not self.robot.fallen
        if good and self.find:                       # the search is content, but is it the right thing?
            at = transform(self.T_true_map, np.array([self.final["search"]["candidate"]], float))[0]
            good = any(i.label == self.find and np.linalg.norm(at - np.asarray(i.center)) < 0.5 for i in self.world.items)
        e = np.array([x[1] for x in self.errors]) if self.errors else np.zeros(1)
        return {"scene": self.world.name, "success": bool(good),
                **(self.final or {"mode": "timeout", "time_s": round(self.robot.t, 1)}), "goal_distance_m": None if d is None else round(d, 3),
                "collisions": self.robot.contacts[:6], "fallen": self.robot.fallen, "min_clearance_m": round(float(self.min_clearance), 3),
                "min_pedestrian_gap_m": None if np.isinf(self.min_walker) else round(float(self.min_walker), 3),
                "odometry_rmse_cm": round(float(np.sqrt((e ** 2).mean()) * 100), 2), "odometry_max_cm": round(float(e.max() * 100), 2),
                "control_sessions": self.sessions, "events": self.events[:40]}

    def close(self) -> None:
        self.stop.set()
        for c in (self.imu_ring, self.scan_ring, self.robot_slot, self.command, self.odom, self.report, self.guidance) + ((self.image_slot,) if self.camera else ()) + ((self.near_slot,) if self.depth else ()):
            c.close()


def main(argv=None) -> None:
    import argparse
    import signal

    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("scene", choices=sorted(SCENES))
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--camera", default="", help="forward, factory or a camera file")
    ap.add_argument("--depth", action="store_true", help="depth camera that sees the floor in front of the feet")
    ap.add_argument("--duration", type=float, default=90.0)
    ap.add_argument("--no-mission", action="store_true", help="wait for goals and arming from the command line")
    ap.add_argument("--find", default="", help="ask for this thing instead of giving the goal of the scene")
    ap.add_argument("--prefix", default="sim_")
    ap.add_argument("--save", help="write the trace (.npz)")
    a = ap.parse_args(argv)
    sim = LiveRobot(a.scene, a.seed, a.camera, mission=not a.no_mission, find=a.find, depth=a.depth, prefix=a.prefix)
    for s in (signal.SIGTERM, signal.SIGINT):
        signal.signal(s, lambda *_: sim.stop.set())
    try:
        r = sim.run(a.duration)
        print(json.dumps(r, ensure_ascii=False), flush=True)
        print(sim.lat.table(), flush=True)
        if a.save:
            np.savez_compressed(a.save, trace=np.array(sim.trace), errors=np.array(sim.errors))
    finally:
        sim.close()


if __name__ == "__main__":
    main()
