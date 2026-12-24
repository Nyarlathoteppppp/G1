"""Going to a thing given by name, with and without knowledge from an earlier task. Simulation, lockstep.

    python -I -m realtime.benchmarks.find_object --runs 8 --jobs 4 [--detector sim|owlv2] [--latency 0.5]

Every run consists of up to four tasks in the office scene:

    new      the robot has no map, the thing is in another room
    again    a second task from another place, with the stored map and the stored things
    moved    like `again`, but the thing has been carried to another room in the meantime
    fresh    the same start as `again` without the stored knowledge, for comparison

All starts are drawn at random, two for every run. `sim` is a stand-in with true boxes, late answers, misses and a carton that
looks like the thing from afar; with `--lookalike` from close by as well, and then nothing but luck can tell them apart.
`owlv2` runs the real network on the rendered pictures (needs OWLV2_WEIGHTS and an environment with PyTorch).
"""
from __future__ import annotations

import argparse
import json
import multiprocessing as mp
import os
import tempfile
from pathlib import Path

import numpy as np

from realtime.benchmarks.closed_loop_batch import start_poses
from realtime.config import g1
from realtime.simulation.world import SCENES

TASKS = ("new", "again", "moved", "fresh")
OTHER_PLACE = (-1.2, 2.9)            # upper left room, seen from its door only


def make_detector(a: dict, seed: int):
    from realtime.semantic_memory.depth import ViewConfig
    from realtime.simulation.detector import DetectorConfig, InlineDetector, SimDetector

    latency = (a["latency"], 0.1 * a["latency"])
    if a["detector"] == "sim":
        c = DetectorConfig(latency, a["miss"], looks_like={"carton": "extinguisher"})
        c.near_px = np.inf if a["lookalike"] else c.near_px
        return SimDetector(c, seed, ViewConfig(patch=16))
    from realtime.vision.open_vocabulary import Owlv2
    return InlineDetector(Owlv2(os.environ["OWLV2_WEIGHTS"], threads=a["threads"]), latency, seed)


def one(job: tuple) -> list[dict]:
    a, seed, starts = job
    from realtime.runtime.core import RealtimeCore
    from realtime.runtime.search import SearchConfig
    from realtime.simulation.closed_loop import ClosedLoop, RunConfig

    out = []
    with tempfile.TemporaryDirectory(dir=a["tmp"]) as d:
        truth = None
        for task in a["tasks"]:
            world = SCENES["office"]()
            world.start = starts[task != "new"]
            if task == "moved":
                for i in world.items:
                    if i.label == world.target:
                        i.center = (*OTHER_PLACE, i.center[2])
            stored = d if task in ("again", "moved") else None
            if stored and truth is None:
                continue
            core = RealtimeCore(g1.core_config(), stored=stored)
            sim = ClosedLoop(world, RunConfig(seed, a["max_time"], camera="forward", camera_size=(640, 480) if a["detector"] != "sim" else (320, 240), find=a["phrase"]),
                             core, detector=make_detector(a, seed), T_true_map=truth if stored else None)
            sim.search_config = SearchConfig(**a["search"]) if a["search"] else None
            r = sim.run()
            s = r.get("search", {})
            out.append({"task": task, "seed": seed, "start": list(world.start), **{k: r[k] for k in ("success", "time_s", "path_m", "collisions", "fallen", "min_clearance_m", "wall_s")},
                        **{k: s.get(k) for k in ("state", "duration_s", "error_m", "robot_to_thing_m", "ruled_out", "things", "score")}, "map_error_cm": r["map_error_cm"], "log": s.get("log")})
            if task == "new" and r["success"]:
                core.map.save(d)
                truth = sim.T_true_map
            if a["out"]:
                np.savez_compressed(Path(a["out"], f"{task}_{seed}.npz"), trace=np.array(sim.trace), T_true_map=sim.T_true_map)
                if getattr(sim.detector, "keep", None):
                    np.savez_compressed(Path(a["out"], f"{task}_{seed}_pictures.npz"), pictures=np.array([k[1] for k in sim.detector.keep]))
    return out


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--runs", type=int, default=4)
    ap.add_argument("--first", type=int, default=0)
    ap.add_argument("--jobs", type=int, default=2)
    ap.add_argument("--task", action="append", choices=TASKS)
    ap.add_argument("--phrase", default="extinguisher")
    ap.add_argument("--detector", default="sim", choices=["sim", "owlv2"])
    ap.add_argument("--latency", type=float, default=0.5, help="exposure to answer [s]")
    ap.add_argument("--miss", type=float, default=0.15)
    ap.add_argument("--lookalike", action="store_true", help="the carton is taken for the thing at any distance")
    ap.add_argument("--accept", type=float)
    ap.add_argument("--confirm", type=float)
    ap.add_argument("--threads", type=int, default=1)
    ap.add_argument("--max-time", type=float, default=240.0)
    ap.add_argument("--tmp", help="directory for the stored maps")
    ap.add_argument("--out")
    ap.add_argument("--log", help="append one JSON line per task")
    a = vars(ap.parse_args(argv))
    a["tasks"] = a.pop("task") or list(TASKS)
    a["search"] = {k: a.pop(k) for k in ("accept", "confirm") if a[k] is not None} if a["accept"] or a["confirm"] else {}
    if a["out"]:
        Path(a["out"]).mkdir(parents=True, exist_ok=True)
    starts = start_poses("office", 2 * (a["first"] + a["runs"]), seed=7)[2 * a["first"]:]
    rows = []
    with mp.get_context("spawn").Pool(a["jobs"], maxtasksperchild=1) as pool:
        for rs in pool.imap_unordered(one, [(a, a["first"] + k, starts[2 * k:2 * k + 2]) for k in range(a["runs"])]):
            for r in rs:
                rows.append(r)
                print(json.dumps(r, ensure_ascii=False, default=str), flush=True)
                if a["log"]:
                    with open(a["log"], "a") as f:
                        f.write(json.dumps(r, ensure_ascii=False, default=str) + "\n")
    print("summary")
    for t in a["tasks"]:
        g = [r for r in rows if r["task"] == t]
        ok = [r for r in g if r["success"]]
        if g:
            print(json.dumps({"task": t, "runs": len(g), "found": len(ok), "wrong_thing": sum(r["state"] == "found" and not r["success"] for r in g), "duration_s_p50_max": None if not ok else [float(np.median([r["duration_s"] for r in ok])), max(r["duration_s"] for r in ok)],
                              "path_m_p50": None if not ok else float(np.median([r["path_m"] for r in ok])), "error_m_max": max((r["error_m"] for r in ok), default=None),
                              "ruled_out": sum(r["ruled_out"] or 0 for r in g), "collisions": sum(bool(r["collisions"]) for r in g)}))


if __name__ == "__main__":
    main()
