"""The complete deployment chain against a simulated G1 behind DDS.

    mock robot -(DDS, loopback, domain 1)-> adapter -(shared memory)-> control + mapping -> adapter -(sport service)-> mock robot

    python -I -m realtime.benchmarks.dds_loop office --dds-python <interpreter with cyclonedds 0.10.x>
    python -I -m realtime.benchmarks.dds_loop office --shadow                # the same without permission to move
    python -I -m realtime.benchmarks.dds_loop office --fault takeover:20:2   # faults of the mock robot, see g1_adapter/mock_robot.py

Every process is the one that runs on the robot. What the mock robot does is an assumption about the firmware, and its
body is a simulation. The domain cannot be 0, so no real robot can be reached.
"""
from __future__ import annotations

import argparse
import json
import os
import signal
import socket
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import numpy as np

from realtime.g1_adapter.motion import CONFIRM_PHRASE, CONFIRM_VARIABLE
from realtime.runtime.links import ask

ROOT = Path(__file__).resolve().parents[2]
GOALS = {"office": (11.3, 2.4), "crossing": (10.0, 0.0), "ledge": (8.0, 0.0)}     # the robot starts at the origin and looks along x


def launch(python: str, module: str, *args: str, log: Path, env: dict | None = None) -> subprocess.Popen:
    code = f"import sys; sys.path.insert(0, {str(ROOT)!r}); sys.argv = sys.argv[1:]; import runpy; runpy.run_module(sys.argv[0], run_name='__main__', alter_sys=True)"
    return subprocess.Popen([python, "-I", "-c", code, module, *args], stdout=log.open("w"), stderr=subprocess.STDOUT, env={**os.environ, **(env or {})})


def end(p: subprocess.Popen, timeout: float = 25.0) -> None:
    if p.poll() is None:
        p.send_signal(signal.SIGTERM)
        try:
            p.wait(timeout)
        except subprocess.TimeoutExpired:
            p.kill()
            p.wait()


def status(prefix: str) -> tuple[dict, dict]:
    try:
        return tuple(ask(k, {"do": "status"}, 1.0, prefix) for k in ("control", "mapping"))
    except (OSError, TimeoutError):
        return {}, {}


def run(a: argparse.Namespace) -> dict:
    out = Path(a.log or tempfile.mkdtemp(prefix="dds_loop_"))
    out.mkdir(parents=True, exist_ok=True)
    prefix, domain = f"dds{os.getpid()}_", str(a.domain)
    registry = out / "robots.toml"
    registry.write_text(f'[[robot]]\nname = "mock"\nhostname = "{socket.gethostname()}"\nmode_machine = 5\n')
    report = out / "mock.json"
    live = [] if a.shadow else ["--live", "--robots", str(registry)]
    processes, events, begin = [], [], time.monotonic()

    def note(text: str) -> None:
        events.append((round(time.monotonic() - begin, 2), text))
        print(f"[{events[-1][0]:7.2f}] {text}", flush=True)

    result = {"scene": a.scene, "shadow": a.shadow, "faults": a.fault, "mode": "timeout"}
    try:
        runtime = launch(sys.executable, "realtime.runtime.app", "run", "--prefix", prefix, "--log", str(out), log=out / "runtime.log")
        processes.append(runtime)
        mock = launch(a.dds_python, "realtime.g1_adapter.mock_robot", "--body", "sim", "--scene", a.scene, "--domain", domain,
                      "--seconds", str(a.seconds + 15), "--report", str(report), *[f"--fault={f}" for f in a.fault], log=out / "mock.log")
        processes.append(mock)
        adapter = launch(a.dds_python, "realtime.g1_adapter", "--mock", "--domain", domain, "--prefix", prefix, *live, log=out / "adapter.log",
                         env={} if a.shadow else {CONFIRM_VARIABLE: CONFIRM_PHRASE})
        processes.append(adapter)
        goal, sent, armed, last = GOALS[a.scene], False, False, None
        next_arm = next_goal = 0.0
        while time.monotonic() - begin < a.seconds:
            time.sleep(0.1)
            for p, name in ((runtime, "runtime"), (mock, "mock robot"), (adapter, "adapter")):
                if p.poll() is not None:
                    raise RuntimeError(f"the {name} process has ended, see {out}")
            c, m = status(prefix)
            if not c:
                continue
            now = (c.get("mode"), c.get("safety"), tuple(c.get("reasons") or ()))
            if now != last:
                last = now
                note(f"{now[0]} / {now[1]} {','.join(now[2])}")
            if (not sent or a.rearm and c.get("mode") == "idle") and m.get("localised") and time.monotonic() > next_goal:      # a new odometry drops the goal
                next_goal = time.monotonic() + 2.0
                sent = bool(ask("mapping", {"do": "goto", "x": goal[0], "y": goal[1]}, 1.0, prefix).get("ok"))
            if sent and not armed and time.monotonic() > next_arm:
                next_arm = time.monotonic() + 0.3
                armed = bool(ask("control", {"do": "arm"}, 1.0, prefix).get("ok"))
                if armed:
                    note("armed")
            if a.rearm and armed and c.get("safety") in ("latched", "ready"):       # after a takeover a person has to arm again
                armed = False
                next_arm = time.monotonic() + 1.0
            if c.get("mode") in ("arrived", "failed"):
                result["mode"], result["time_s"] = c["mode"], events[-1][0]
                break
        result["adapter"] = c.get("adapter")
    except RuntimeError as e:
        result["error"] = str(e)
    finally:
        for p in processes[::-1]:           # adapter first: it sends zero velocity
            end(p)
    if report.exists():
        r = json.loads(report.read_text())
        trace = np.array(r["trace"])
        result["goal_distance_m"] = round(float(np.linalg.norm(trace[-1, 1:3] - goal)), 3)
        result["walked_m"] = round(float(np.linalg.norm(np.diff(trace[:, 1:3], axis=0), axis=1).sum()), 2)
        sent = np.array(r["received"]) if r["received"] else np.zeros((0, 5))
        result["commands_received"] = len(sent)
        if len(sent) > 2:
            result["command_interval_ms_p50_p95_max"] = [round(1e3 * float(v), 1) for v in (*np.percentile(np.diff(sent[:, 0]), [50, 95]), np.diff(sent[:, 0]).max())]
        result |= {"collisions": r.get("collisions"), "fallen": r.get("fallen"), "mock_late_ms_max": round(r["late_ms_max"], 1)}
    for name in ("control", "mapping"):
        f = out / f"{name}.json"
        if f.exists():
            result[name] = json.loads(f.read_text())
    result["events"], result["log"] = events, str(out)
    return result


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("scene", choices=sorted(GOALS))
    p.add_argument("--dds-python", default=os.environ.get("G1_DDS_PYTHON", sys.executable))
    p.add_argument("--domain", type=int, default=1)
    p.add_argument("--seconds", type=float, default=120.0)
    p.add_argument("--shadow", action="store_true", help="the adapter gets no permission to move the robot")
    p.add_argument("--rearm", action="store_true", help="act as an operator who arms again after every latched fault and repeats a goal that was dropped")
    p.add_argument("--fault", action="append", default=[], help="kind:start:duration[:value] of the mock robot")
    p.add_argument("--log", help="directory for the logs of all processes")
    a = p.parse_args()
    if a.domain == 0:
        p.error("domain 0 is the real robot")
    r = run(a)
    print(json.dumps(r, ensure_ascii=False, indent=1))
    return 0 if r["mode"] == "arrived" or a.shadow else 1


if __name__ == "__main__":
    raise SystemExit(main())
