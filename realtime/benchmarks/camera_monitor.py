"""What the camera monitor reports, how soon, and what a correction is worth to the coloured map. Lock-step simulation only.

    python -m realtime.benchmarks.camera_monitor office --seed 3 --error 1:2:15 --out runs.jsonl
    python -m realtime.benchmarks.camera_monitor office --seed 3 --knock 1:2:15:60 --out runs.jsonl

One walk over several goals, with a rest at each. Its scans and images go to several maps, which differ only in what they
believe about the camera: the truth ("right"), or a calibration that is off by DEG:CM:MS on all axes at once, either only
watched or corrected ("adopt"). With --knock the camera itself changes at the given time, and "right" is told.
Every fifth image is kept from all maps. At the end it shows how well the colours fit, seen with the true calibration.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from realtime.benchmarks.fusion_ablation import Prepared, score
from realtime.calibration.state import DISPLAY_UNITS, CameraCalibration, injection
from realtime.config import g1
from realtime.runtime.map_server import MapServer
from realtime.runtime.messages import PoseHistory
from realtime.sensors.camera_utils import camera_motion
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.world import SCENES

TOURS = {"office": [(11.3, 2.4), (10.8, -2.4), (5.5, -2.1), (0.0, 0.0), (0.2, 2.4), (5.0, 2.9), (6.8, 0.6), (11.5, -2.4), (11.8, 0.0)],
         "crossing": [(10.0, 0.0), (5.0, 3.6), (0.0, 0.0), (5.0, -3.6), (10.0, 0.0), (5.0, 0.0)]}


class Case:
    """A map of its own and what it believes about the camera."""

    def __init__(self, name: str, sim: ClosedLoop, belief=None, adopt: bool = False):
        self.name, self.sim, self.belief = name, sim, belief      # None: always the truth
        self.said: list = []
        self.server = MapServer(g1.core_config())
        self.monitor = self.server.watch_cameras(adopt, say=lambda text: self.said.append((round(sim.robot.t, 1), text)))
        self.track: list = []

    def on_image(self, image: np.ndarray, t: float) -> None:
        self.server.offer_image(0, self.belief or self.sim.camera.truth, image, t)

    def on_packet(self, p) -> None:
        self.server.on_packet(p)
        c = self.monitor._cameras.get(0)
        if self.monitor.step() and c is not None and c.status is not None:
            e = c.status.calibration.minus(CameraCalibration.of(self.sim.camera.truth)) * DISPLAY_UNITS
            self.track.append((c.t, np.linalg.norm(e[:3]), np.linalg.norm(e[3:6]), e[6], c.status.health.value))

    def result(self, held: dict) -> dict:
        s, e = self.monitor.status()["0"], np.array([x[:4] for x in self.track[-10:]])
        out = {"case": self.name, "said": self.said, "state": s["state"], "reasons": s["reasons"], "deviation": s["deviation"], "changes_s_ago": s["changes_s_ago"],
               "converged_s": next((round(float(x[0]), 1) for x in self.track if x[4] == "converged"), None), "adopted": [a["t"] for a in s["adopted"]],
               "final_error_deg_cm_ms": np.round(np.abs(e[:, 1:]).mean(0), 2).tolist(), "keyframes": s["keyframes"], "cpu_ms": round(1e3 * s["cpu_s"] / max(1, s["keyframes"]))}
        return out | {k: score(p, self.server.color, 1, p.cam.time_offset, p.cam.readout_time, flow=False)["psnr"] for k, p in held.items()}


def run(a: argparse.Namespace) -> list[dict]:
    world = SCENES[a.scene]()
    tour = TOURS[a.scene]
    world.goal = (*tour[0], None)
    sim = ClosedLoop(world, RunConfig(a.seed, a.seconds, camera=a.camera, camera_size=tuple(a.size), camera_error=a.knock or (), tour=tuple(tour[1:]), rest=a.rest, progress=a.progress))
    model, true = sim.camera.model, CameraCalibration.of(sim.camera.model)
    cases = [Case("right", sim)]
    for e in a.error or ([(0.0, 0.0, 0.0)] if a.knock else [(1.0, 2.0, 15.0)]):
        belief = true.plus(-injection(*e)).apply(model)
        cases += [Case(":".join(f"{v:g}" for v in e) + (" adopt" if adopt else ""), sim, belief, adopt) for adopt in ((False, True) if not a.watch_only else (False,))]
    poses, held, core = PoseHistory(1e9), [], sim.core.map
    on_packet, count = core.on_packet, [0]

    def packet(p):
        poses.add(p.trajectory)
        for c in cases:
            c.on_packet(p)
        return on_packet(p)

    def image(k, cam, im, t):
        count[0] += 1
        if count[0] % 5 == 0:
            held.append((t, im, sim.camera.truth))
        else:
            for c in cases:
                c.on_image(im, t)

    core.on_packet, core.offer_image = packet, image
    report = sim.run()
    # Both halves are seen in the final map, so the first one tells what happens to places that were coloured before a correction.
    middle, sets = 0.5 * a.seconds, {}
    for name, part in (("psnr_first_half", [h for h in held if h[0] < middle]), ("psnr_second_half", [h for h in held if h[0] >= middle])):
        part = [h for h in part if h[2] is held[-1][2] and camera_motion(poses, h[2], h[0] + h[2].time_offset) is not None]
        if part:
            sets[name] = Prepared(part[0][2], [], np.array([h[0] for h in part]), [h[1] for h in part], poses, np.zeros(len(part)))
    about = {"scene": a.scene, "seed": a.seed, "camera": a.camera, "knock": a.knock, "seconds": report["time_s"], "path_m": report["path_m"],
             "odometry_rmse_cm": report["odometry"]["rmse_cm"], "collisions": len(report["collisions"])}
    return [about | c.result(sets) for c in cases]


def main(argv=None) -> None:
    def numbers(text: str) -> tuple:
        return tuple(float(v) for v in text.split(":"))

    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0], formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scene", choices=sorted(TOURS))
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--seconds", type=float, default=180.0)
    ap.add_argument("--rest", type=float, default=3.0, help="how long the robot stands at every goal [s]")
    ap.add_argument("--camera", default="forward", choices=["forward", "factory"])
    ap.add_argument("--size", type=int, nargs=2, default=(320, 240))
    ap.add_argument("--error", type=numbers, action="append", metavar="DEG:CM:MS", help="what a map gets wrong from the start, can be repeated")
    ap.add_argument("--knock", type=numbers, metavar="DEG:CM:MS:AT", help="the camera itself changes at this time")
    ap.add_argument("--watch-only", action="store_true", help="no corrected maps")
    ap.add_argument("--progress", action="store_true")
    ap.add_argument("--out", type=Path)
    a = ap.parse_args(argv)
    for r in run(a):
        line = json.dumps(r)
        print(line, flush=True)
        if a.out:
            with a.out.open("a") as f:
                f.write(line + "\n")


if __name__ == "__main__":
    main()
