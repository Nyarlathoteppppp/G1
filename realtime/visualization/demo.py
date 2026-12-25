"""Shows the live map in a browser, fed by the simulator or by a recorded public dataset.

    python -I -m realtime.visualization.demo sim office --camera forward
    python -I -m realtime.visualization.demo grandtour /path/to/2024-11-11-16-14-23 --camera hdr_front --speed 1.0
"""
from __future__ import annotations

import argparse
import json
import logging
import os
import queue
import threading
import time

import numpy as np

from realtime.visualization.live import LiveView

PERIOD = 0.1               # calls of LiveView.update [s]


class Pacer:
    """Holds a replay back to `speed` times real time. It never skips data; if the computer is too slow the replay lags."""

    def __init__(self, speed: float):
        self.speed = speed
        self.start: tuple[float, float] | None = None
        self.lag = 0.0

    def wait(self, t: float) -> None:
        now = time.perf_counter()
        if self.start is None:
            self.start = (now, t)
        due = self.start[0] + (t - self.start[1]) / self.speed
        self.lag = max(self.lag, now - due)
        if due > now:
            time.sleep(due - now)


def prefetch(items, depth: int = 300):
    """Iterates in a thread: decompressing the next few hundred scans takes more than a second and would interrupt the replay."""
    q: queue.Queue = queue.Queue(depth)

    def work() -> None:
        try:
            for x in items:
                q.put(x)
            q.put(None)
        except Exception as e:             # otherwise the replay would wait for ever
            q.put(e)

    threading.Thread(target=work, daemon=True).start()
    while (x := q.get()) is not None:
        if isinstance(x, Exception):
            raise x
        yield x


def finish(view: LiveView, t: float, hold: float) -> None:
    """Sends what is still waiting, then keeps serving the final map."""
    view.ended = True
    view.budget = max(view.budget, 0.05)       # the core is idle now
    end = time.perf_counter() + 60.0
    while view.table.pending and time.perf_counter() < end:
        t += PERIOD
        view.update(t)
        time.sleep(0.02)
    view.update(t + 1.0)
    time.sleep(0.2)
    lat = view.core.lat.summary()
    print(json.dumps({"live_view_ms": lat["stages_ms"]["live_view"], "events": lat["events"], **view.stats(),
                      "loadavg": [round(v, 2) for v in os.getloadavg()]}), flush=True)
    stop = time.perf_counter() + hold
    while hold < 0 or time.perf_counter() < stop:
        time.sleep(0.2)


def run_sim(a: argparse.Namespace) -> None:
    from realtime.simulation.closed_loop import ClosedLoop, RunConfig
    from realtime.simulation.world import SCENES

    sim = ClosedLoop(SCENES[a.name](), RunConfig(a.seed, a.max_time, camera=a.camera, explore=a.explore, forbid=a.forbid))
    view = LiveView(sim.core, a.host, a.port, a.budget_ms, source=f"仿真 {a.name}")
    print(view.url, flush=True)
    pace = Pacer(a.speed)

    def tick() -> None:
        pace.wait(sim.robot.t)
        view.update(sim.robot.t)

    sim.every(0.05, PERIOD, tick)
    report = sim.run()
    print(json.dumps({k: report[k] for k in ("scene", "success", "mode", "time_s", "path_m", "wall_s")} | {"lag_s": round(pace.lag, 2)}),
          flush=True)
    finish(view, sim.robot.t, a.hold)
    view.close()


def grandtour_core(mission):
    """Core for the ANYmal recordings of the dataset. Its sensor box is about 0.93 m above the ground."""
    from realtime.benchmarks.lio_grandtour import make_config
    from realtime.geometry import inv
    from realtime.runtime.core import CoreConfig, RealtimeCore

    lio = make_config(mission, [])
    lio.T_body_imu = T = inv(mission.T_imu("box_base"))
    return RealtimeCore(CoreConfig(lio=lio, T_body_imu=T, sensor_height=0.93))


def run_grandtour(a: argparse.Namespace) -> None:
    from realtime.sensors.grandtour import GrandTourMission

    mission = GrandTourMission(a.name)
    core = grandtour_core(mission)
    view = LiveView(core, a.host, a.port, a.budget_ms, source=f"公开数据回放 GrandTour {mission.root.name}（四足机器人）", robot="quadruped")
    print(view.url, flush=True)
    cam = mission.camera(a.camera) if a.camera else None
    stamps = mission.image_stamps(a.camera) if cam else np.zeros(0)
    imu, k, i = mission.imu(), 0, 0
    pace, last_image, t = Pacer(a.speed), -np.inf, 0.0
    begin = None
    for scan in prefetch(mission.scans(a.start, a.stop)):
        t = scan.t_end
        begin = t if begin is None else begin
        if t - begin > a.max_time:
            break
        pace.wait(t)
        arrived = time.perf_counter()
        j = int(np.searchsorted(imu[:, 0], t + 0.006))
        core.on_imu(imu[k:j])
        k = j
        core.on_scan(scan)
        # Decoding is expensive, so only images that the core would fuse are read.
        n = int(np.searchsorted(stamps, t))
        if n > i and stamps[n - 1] - last_image >= core.cfg.color_period:
            last_image = float(stamps[n - 1])
            core.offer_image(0, cam, mission.image(a.camera, n - 1, cam).image, last_image)
        i = n
        core.background(t)
        # The age on the page is the measured processing time of this scan. The lag of the replay is not part of it.
        view.update(t + time.perf_counter() - arrived)
    print(json.dumps({"scans": core.scan_count, "lag_s": round(pace.lag, 2), **core.status()}), flush=True)
    finish(view, t, a.hold)
    view.close()


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("what", choices=["sim", "grandtour"])
    ap.add_argument("name", help="office, crossing, ledge or glass; for grandtour the path of the mission")
    ap.add_argument("--camera", default="", help="sim: forward or factory; grandtour: hdr_front, alphasense_front_center")
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--host", default="127.0.0.1", help="the default is only reachable from this computer")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--budget-ms", type=float, default=3.0)
    ap.add_argument("--max-time", type=float, default=90.0, help="end of the run [s]")
    ap.add_argument("--hold", type=float, default=-1.0, help="keep serving the final map for this long [s], negative = until interrupted")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--explore", action="store_true", help="sim: search instead of driving to a known goal")
    ap.add_argument("--forbid", action="store_true", help="sim: the simulated operator closes what no sensor shows: the glass in the scene `glass`")
    ap.add_argument("--start", type=int, default=0, help="grandtour: first scan")
    ap.add_argument("--stop", type=int, default=None, help="grandtour: last scan")
    a = ap.parse_args()
    logging.basicConfig(level=logging.WARNING)
    try:
        (run_sim if a.what == "sim" else run_grandtour)(a)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
