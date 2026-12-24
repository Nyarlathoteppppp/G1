"""What the robot does when a part of the system fails, against what it is supposed to do. Simulation, lockstep.

    python -I -m realtime.benchmarks.fault_matrix --log faults.jsonl [--runs 3] [--scene crossing] [--kind lidar_loss --kind estop]

Every run has one fault, which begins while the robot walks. The short one is over before the robot has to give anything
up, the long one is not. `CASES` says what has to happen. Its numbers are those of ARCHITECTURE.md and stand here a second
time on purpose, so that a limit that is changed somewhere else is noticed. The simulated operator arms the robot again two
seconds after the end of the fault, if that is necessary, and repeats the order if it was dropped.

`none` is the same walk without a fault. A run that is in the log is not repeated; the expectations are applied to the log
every time, so they can be corrected without new runs.
"""
from __future__ import annotations

import argparse
import json
import multiprocessing as mp
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from realtime import _core
from realtime.benchmarks.closed_loop_batch import start_poses
from realtime.simulation.world import SCENES

BEGIN = 10.0          # of every fault [s]; the robot is armed at about 6 s
REACTION = 2.0        # of the operator, after the end of the fault [s]
GATE = 0.10           # one round of the safety gate and the way of its answer to the robot, at most [s]
BRAKING = 0.25        # what the simulated robot needs to come to rest, at most [m]
RESUME = 1.0          # inputs are good again -> commands pass, at most: next scan, 0.5 s of good inputs, `GATE` [s]


@dataclass(frozen=True)
class Case:
    kind: str
    duration: float
    value: float = 0.3
    stop: float | None = None    # the command is zero this long after the beginning and stays so [s]. None: the robot must not be stopped
    operator: bool = False       # somebody has to arm the robot again, and it does not move before
    reason: str = ""             # what the safety gate or the navigator has to say about it
    parts: tuple = ()            # faults of the simulation, if it is not the one with the name `kind`
    needs: str = ""              # camera, model (learned planner) or detector (and the order to find something)
    result: str = "arrived"

    @property
    def name(self) -> str:
        return f"{self.kind}:{self.duration:g}"


# The adapter process reads all sensors of the robot and sends the commands, so all of them go with it.
ADAPTER = ("lidar_loss", "imu_loss", "state_loss", "command_loss")
SILENT = "mapping process is silent"
CASES = [
    Case("none", 0.0),
    # Sensors. More than 0.30 s without a scan, 0.10 s without the IMU or 0.20 s without the robot state stop the robot. After more
    # than 1 s of an unknown pose, or 1 s without the robot state, an operator has to look at it.
    Case("lidar_loss", 1.0, stop=0.30 + GATE, reason="lidar_timeout"),
    Case("lidar_loss", 4.0, stop=0.30 + GATE, reason="lidar_timeout", operator=True),
    Case("lidar_thin", 2.0, 0.5), Case("lidar_thin", 10.0, 0.5),
    Case("imu_loss", 0.5, stop=0.10 + GATE, reason="imu_timeout"),
    Case("imu_loss", 4.0, stop=0.10 + GATE, reason="imu_timeout", operator=True),
    Case("state_loss", 0.5, stop=0.20 + GATE, reason="robot_state_lost"),
    Case("state_loss", 3.0, stop=0.20 + GATE, reason="robot_state_lost", operator=True),
    Case("legs_stuck", 2.0), Case("legs_stuck", 15.0, reason="motion_conflict"),       # stops now and then, and walks on once both agree
    Case("camera_loss", 2.0, needs="camera"), Case("camera_loss", 10.0, needs="camera"),
    Case("camera_clock", 2.0, 5.0, needs="camera"), Case("camera_clock", 10.0, -5.0, needs="camera"),
    # Software. A plan may be 0.30 s old. Without the mapping half the robot follows the known route for 5 s.
    Case("slow_perception", 1.0, stop=0.30 + GATE, reason="lidar_timeout"),
    Case("slow_perception", 5.0, stop=0.30 + GATE, reason="lidar_timeout"),
    Case("plan_loss", 1.0, stop=0.30 + GATE, reason="command_stale"),
    Case("plan_loss", 5.0, stop=0.30 + GATE, reason="command_stale"),
    Case("control_restart", 1.5, stop=0.40 + GATE, operator=True), Case("control_restart", 5.0, stop=0.40 + GATE, operator=True),
    Case("lost_map", 3.0), Case("lost_map", 12.0, stop=5.0 + 0.1 + GATE, reason=SILENT),
    Case("map_restart", 1.5, 3.0), Case("map_restart", 12.0, 3.0, stop=5.0 + 0.1 + GATE, reason=SILENT),
    Case("map_restart_empty", 1.5, -1.0, parts=("map_restart",)),
    Case("map_restart_empty", 12.0, -1.0, stop=5.0 + 0.1 + GATE, reason=SILENT, parts=("map_restart",)),
    Case("model_loss", 2.0, needs="model"), Case("model_loss", 10.0, needs="model"),
    Case("detector_loss", 10.0, needs="detector", result="found"), Case("detector_loss", 200.0, needs="detector", result="unconfirmed"),
    # Way to the robot. It stops by itself 0.40 s after the last command; after 1.5 s of not following an operator is needed.
    Case("command_loss", 1.0, stop=0.40 + GATE), Case("command_loss", 4.0, stop=0.40 + GATE, reason="not_following_commands", operator=True),
    Case("adapter_restart", 0.8, stop=0.40 + GATE, parts=ADAPTER, reason="imu_timeout"),
    Case("adapter_restart", 1.5, stop=0.40 + GATE, operator=True, parts=ADAPTER), Case("adapter_restart", 5.0, stop=0.40 + GATE, operator=True, parts=ADAPTER),
    Case("takeover", 0.5, stop=GATE, reason="manual_takeover", operator=True), Case("takeover", 5.0, stop=GATE, reason="manual_takeover", operator=True),
    Case("estop", 0.5, stop=GATE, reason="estop", operator=True), Case("estop", 75.0, stop=GATE, reason="estop", operator=True),
]


def poses(scene: str, n: int, cell: float = 0.1) -> list[tuple]:
    """The start poses with the shortest ways to the goal from 7 m on, 2 m apart: the robot is still on its way when the fault begins,
    and a run does not take longer than necessary."""
    w, lo = SCENES[scene](), np.array([-12.0, -12.0])
    room = np.array([[w.clearance(np.array([lo[0] + (i + 0.5) * cell, lo[1] + (j + 0.5) * cell, 0.0])) for i in range(340)] for j in range(240)], np.float32)
    grid = _core.Grid(np.where(room > 0.05, 1, 2).astype(np.uint8), room, cell, lo)
    way = _core.cost_to_go(grid, np.array([w.goal[:2]], float), np.zeros(1, np.float32), _core.GridPlannerConfig())
    def length(p) -> float:
        i, j = np.floor((np.asarray(p[:2]) - lo) / cell).astype(int)
        return float(way[j, i])

    out = []
    for p in sorted((p for p in start_poses(scene, 60) if length(p) > 7.0), key=length):
        if len(out) < n and all(np.hypot(p[0] - q[0], p[1] - q[1]) > 2.0 for q in out):
            out.append(p)
    return out


def one(job: tuple) -> dict:
    scene, case, seed, start, out = job
    from realtime.semantic_memory.depth import ViewConfig
    from realtime.simulation.closed_loop import ClosedLoop, Fault, RunConfig
    from realtime.simulation.detector import DetectorConfig, SimDetector
    from realtime.vision.lingbot_local import OraclePredictor

    world = SCENES[scene]()
    world.start = start
    t0, t1, find = BEGIN, BEGIN + case.duration, case.needs == "detector"
    faults = tuple(Fault(k, t0, case.duration, case.value) for k in case.parts or (case.kind,)) if case.kind != "none" else ()
    run = RunConfig(seed, 260.0 if find else t1 + 80.0, camera="forward" if case.needs in ("camera", "detector") else "", find=world.target if find else "", faults=faults)
    sim = ClosedLoop(world, run, predictor=OraclePredictor() if case.needs == "model" else None,
                     detector=SimDetector(DetectorConfig(looks_like={"carton": "extinguisher"}), seed, ViewConfig(patch=16)) if find else None)
    sim.at(t1 + REACTION, setattr, run, "rearm", True)
    plan, offer, notes, fused, arrived = sim.core.plan, sim.core.offer_image, {}, [], {}

    def watch(now):
        n = plan(now)
        if n is not None and n.note and t0 <= now <= t1 + 0.5:
            notes[n.note] = True
        t = sim.core.map._last_color.get(0)
        if t is not None and (not fused or t != fused[-1][1]):
            fused.append((now, t))
        return n

    def offered(k, cam, image, t, **kw):
        arrived[t] = sim.robot.t
        offer(k, cam, image, t, **kw)
    sim.core.plan, sim.core.offer_image = watch, offered
    r = sim.run()
    trace, events = np.array(sim.trace), [e for e in sim.core.safety.events if e[0] >= t0]
    walked = [g[0] for g in sim.gate if g[1] == "active"]
    armed = [t for t, what in events if what == "armed" and max((a for a in walked if a < t), default=0.0) <= t1 + 0.5]     # closed since the fault
    reasons = {x: True for g in sim.gate if t0 <= g[0] <= t1 + 0.5 for x in g[2] if x not in ("protective_slow", "protective_stop", "turn_blocked")}
    until = max(t1, armed[0]) if armed else t1
    before = [e for e in sim.executed if e[0] <= until]
    zero = None if not before or any(before[-1][1:]) else before[-1][0]                      # the command has been zero from here to `until`
    again = next((e[0] for e in sim.executed if e[0] > until and any(e[1:])), None)
    back = next((g[0] for g in sim.gate if g[0] >= t1 and g[1] == "active" and "command_stale" not in g[2]), None)
    walking = (trace[:, 0] >= t0 - 0.05) & (trace[:, 0] <= (t1 if zero is None else max(zero, t0) + 1.0))
    row = {"scene": scene, "case": case.name, "seed": seed, "start": start,
           "result": r["search"]["state"] if find else r["mode"], "time_s": r["time_s"], "goal_distance_m": r["goal_distance_m"], "fallen": r["fallen"],
           "contacts": [c for c in sim.robot.contacts if c["t"] >= t0], "contacts_before": sum(c["t"] < t0 for c in sim.robot.contacts),
           "min_clearance_m": r["min_clearance_m"], "min_pedestrian_gap_m": r["min_pedestrian_gap_m"],
           "stopped_after": None if zero is None else round(max(0.0, zero - t0), 2), "walked_m": round(float(np.linalg.norm(np.diff(trace[walking, 1:3], axis=0), axis=1).sum()), 2),
           "reasons": list(reasons), "notes": list(notes), "gate": [s for t, s in events if t <= t1 + 0.5 and " -> " in s and "active -> " in s],
           "armed": len(armed), "armed_later": sum(what == "armed" for _, what in events) - len(armed), "active_after": None if back is None else round(back - t1, 2), "moving_after": None if again is None else round(again - t1, 2),
           "recoveries": sum(m == "recovery" for t, m in sim.timeline if t0 <= t), "recoveries_in_fault": sum(m == "recovery" for t, m in sim.timeline if t0 <= t <= t1 + 0.5),
           "odometry_restarts": sim.core.lat.events("odometry_restarted"), "recognised": sim.core.lat.events("recognised"), "map_error_cm": r["map_error_cm"],
           "color_gap_s": round(float(np.diff([a for a, _ in fused]).max()), 2) if len(fused) > 1 else None,
           "stamp_error_s": round(max(abs(t - arrived[t] + run.latency.camera[0]) for _, t in fused), 3) if fused else None,
           "color_back_s": next((round(a - t1, 2) for a, _ in fused if a > t1), None), "events": events[:30], "timeline": [m for m in sim.timeline if m[0] >= t0 - 1.0][:30], "wall_s": r["wall_s"]}
    if find:
        row |= {"error_m": r["search"]["error_m"], "log": r["search"]["log"]}
    if out:
        np.savez_compressed(Path(out, f"{scene}_{case.kind}_{case.duration:g}_{seed}.npz"), trace=trace, executed=np.array(sim.executed),
                            gate=np.array([(g[0], ["init", "ready", "active", "hold", "latched"].index(g[1]), *g[3:]) for g in sim.gate]))
    return row


def violations(r: dict, c: Case) -> list[str]:
    """What was expected and did not happen."""
    out = []
    if r["result"] != c.result or r["fallen"] or (not c.needs == "detector" and r["goal_distance_m"] > 0.6):
        out.append("fallen" if r["fallen"] else f"{r['result']} instead of {c.result}, {r['goal_distance_m']} m from the goal")
    out += [f"walked into {k['what']} at {k['t']:.1f} s" for k in r["contacts"] if k["approach"] > 0.1]
    if r["map_error_cm"] is not None and r["map_error_cm"] > 50:
        out.append(f"recognised at a wrong place, {r['map_error_cm'] / 100:.1f} m off")
    if c.kind == "none":
        return out
    if c.stop is None:
        if unforeseen := [g for g in r["gate"] if not c.reason or c.reason not in g]:
            out.append("the robot was stopped: " + ", ".join(unforeseen))
    else:
        if r["stopped_after"] is None or r["stopped_after"] > c.stop:
            out.append(f"stopped after {r['stopped_after']} s instead of {c.stop:.2f} s")
        if r["walked_m"] > 0.5 * c.stop + BRAKING:
            out.append(f"walked {r['walked_m']} m, {0.5 * c.stop + BRAKING:.2f} m were allowed")
        if not c.operator and (r["active_after"] is None or r["active_after"] > RESUME):
            out.append(f"commands pass {r['active_after']} s after the end")
    if c.reason and c.reason not in r["reasons"] + r["notes"]:
        out.append(f"no {c.reason!r} among {r['reasons'] + r['notes']}")
    if bool(r["armed"]) != c.operator:
        out.append("an operator was needed" if r["armed"] else "nobody had to arm the robot again")
    if r["stamp_error_s"] is not None and r["stamp_error_s"] > 0.1:
        out.append(f"coloured with a stamp that is {r['stamp_error_s']:.1f} s off")
    if r["recoveries_in_fault"] and (c.stop is not None or c.kind in ("model_loss", "camera_loss")):
        out.append("the navigator took the fault for an obstacle")
    return out


def summary(rows: list[dict], cases: list[Case]) -> list[dict]:
    """One line per scene and case. `late_s`: arrival compared with the same walk without a fault, median."""
    out, reference = [], {(r["scene"], r["seed"]): r["time_s"] for r in rows if r["case"] == "none:0" and r["result"] == "arrived"}
    for c in cases:
        for scene in sorted({r["scene"] for r in rows}):
            g = [r for r in rows if (r["scene"], r["case"]) == (scene, c.name)]
            if not g:
                continue

            def worst(key, f=max):
                v = [r[key] for r in g if r[key] is not None]
                return f(v) if v else None
            late = [r["time_s"] - reference[scene, r["seed"]] for r in g if r["result"] == "arrived" and (scene, r["seed"]) in reference]
            wrong = {r["seed"]: v for r in g if (v := violations(r, c))}
            out.append({"kind": c.kind, "duration": c.duration, "scene": scene, "runs": len(g), "as_expected": len(g) - len(wrong),
                        "arrived": sum(r["result"] == c.result for r in g), "robot_walked_into": sum(k["approach"] > 0.1 for r in g for k in r["contacts"]),
                        "people_walked_into_robot": sum(k["approach"] <= 0.1 for r in g for k in r["contacts"]), "stopped_after_s_max": None if any(r["stopped_after"] is None for r in g) else worst("stopped_after"),
                        "walked_m_max": worst("walked_m"), "reasons": sorted({x for r in g for x in r["reasons"]}), "armed": sum(bool(r["armed"]) for r in g),
                        "active_after_s_max": worst("active_after"), "late_s_p50": round(float(np.median(late)), 1) if late else None, "violations": wrong})
    return out


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--kind", action="append", choices=sorted({c.kind for c in CASES}), help="repeat it for several; default: all")
    ap.add_argument("--scene", action="append", choices=["office", "crossing"])
    ap.add_argument("--duration", type=float, action="append", help="only cases with this duration [s]")
    ap.add_argument("--runs", type=int, default=3, help="start poses")
    ap.add_argument("--first", type=int, default=0)
    ap.add_argument("--jobs", type=int, default=1)
    ap.add_argument("--out", help="directory for the traces")
    ap.add_argument("--log", help="append one JSON line per run; finished runs in it are not repeated")
    a = ap.parse_args(argv)
    if a.out:
        Path(a.out).mkdir(parents=True, exist_ok=True)
    rows = [json.loads(x) for x in open(a.log)] if a.log and Path(a.log).exists() else []
    done = {(r["scene"], r["case"], r["seed"]) for r in rows}
    cases = [c for c in CASES if (not a.kind or c.kind in a.kind) and (not a.duration or c.duration in a.duration)]
    starts = {scene: poses(scene, a.first + a.runs) for scene in a.scene or ("office", "crossing")}
    jobs = [(scene, c, k, starts[scene][k], a.out) for k in range(a.first, a.first + a.runs) for c in cases for scene in starts
            if (scene, c.name, k) not in done and (c.needs != "detector" or SCENES[scene]().target)]
    if jobs:
        with mp.get_context("spawn").Pool(a.jobs, maxtasksperchild=4) as pool:
            for r in pool.imap_unordered(one, jobs):
                rows.append(r)
                print(json.dumps(r, ensure_ascii=False), flush=True)
                if a.log:
                    with open(a.log, "a") as f:
                        f.write(json.dumps(r, ensure_ascii=False) + "\n")
    print("summary")
    for s in summary(rows, cases):
        print(json.dumps(s, ensure_ascii=False))


if __name__ == "__main__":
    main()
