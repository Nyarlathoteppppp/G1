"""Low things and edges before the feet of a robot that is switched on, with and without the depth camera of the head.

    python -I -m realtime.benchmarks.near_field --runs 12 --jobs 2 [--scene low|edge] [--log FILE]

Simulation, lock-step. The LiDAR in the head cannot see anything of 12 cm height that is closer than 0.78 m in front of the feet, and
the floor only from 0.86 m on. Each run draws its things, its goal and the unknown error of the camera's mounting from the seed, the same for
both variants.
"""
from __future__ import annotations

import argparse
import json
import multiprocessing as mp

import numpy as np

from realtime.simulation.world import World

BROWN = {"color_a": (0.50, 0.36, 0.20), "color_b": (0.44, 0.30, 0.17), "checker": 0.2}


def low(seed: int) -> World:
    """A thing of 8 to 20 cm height right before the robot, more of them on the way."""
    g = np.random.default_rng(1000 + seed)
    w = World(name="low", start=(0.0, 0.0, 0.0)).floor(-3, -3, 7, 3)
    w.wall(-3, -3, 7, -3).wall(-3, 3, 7, 3).wall(-3, -3, -3, 3).wall(7, -3, 7, 3)
    x, y, depth, width = g.uniform(0.42, 0.52), g.uniform(-0.15, 0.15), g.uniform(0.10, 0.18), g.uniform(0.15, 0.40)
    w.box(x, y - width / 2, 0, x + depth, y + width / 2, g.uniform(0.08, 0.20), label="thing", **BROWN)
    a = g.uniform(-0.4, 0.4)
    w.goal = (float(4.0 * np.cos(a)), float(4.0 * np.sin(a)), None)
    while len(w.items) < 10:
        c = g.uniform([1.3, -2.0], [3.6, 2.0])
        if np.linalg.norm(c - w.goal[:2]) > 0.9:
            s = g.uniform(0.10, 0.45, 2) / 2
            w.box(c[0] - s[0], c[1] - s[1], 0, c[0] + s[0], c[1] + s[1], g.uniform(0.08, 0.25), label="thing", **BROWN)
    return w


def edge(seed: int) -> World:
    """The floor ends 0.55 to 0.85 m before the robot, 0.3 m deep. The way around is on one side."""
    g = np.random.default_rng(2000 + seed)
    e, side = g.uniform(0.55, 0.85), g.choice([-1, 1])
    w = World(name="edge", start=(0.0, 0.0, 0.0), goal=(float(e + 2.6), float(g.uniform(-0.5, 0.5)), None))
    k = {"color_a": (0.45, 0.42, 0.38), "color_b": (0.53, 0.50, 0.45), "checker": 0.6, "label": "floor"}
    y0, y1 = sorted((side * 1.3, side * 3.0))
    w.box(-2.5, -3, -0.5, e, 3, 0, **k).box(e, y0, -0.5, e + 1.5, y1, 0, **k).box(e + 1.5, -3, -0.5, 7, 3, 0, **k)
    w.box(e, -3 if side > 0 else -1.3, -0.5, e + 1.5, 1.3 if side > 0 else 3, -0.3, color_a=(0.28, 0.30, 0.34), color_b=(0.33, 0.35, 0.40), checker=0.5, label="pit")
    return w.wall(-2.5, -3, 7, -3).wall(-2.5, 3, 7, 3).wall(-2.5, -3, -2.5, 3).wall(7, -3, 7, 3)


SCENES = {"low": low, "edge": edge}


def one(job: tuple) -> dict:
    from realtime.simulation.closed_loop import ClosedLoop, RunConfig

    scene, seed, depth, max_time = job
    sim = ClosedLoop(SCENES[scene](seed), RunConfig(seed, max_time, depth=depth))
    r = sim.run()
    return {"scene": scene, "seed": seed, "depth": depth, **{k: r[k] for k in ("success", "mode", "time_s", "path_m", "collisions", "fallen", "min_clearance_m")},
            "camera": r["core"]["near_field"], "safety": r["safety_events"][3:9]}


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--scene", choices=[*SCENES, "all"], default="all")
    ap.add_argument("--runs", type=int, default=12)
    ap.add_argument("--first", type=int, default=0)
    ap.add_argument("--jobs", type=int, default=2)
    ap.add_argument("--max-time", type=float, default=40.0)
    ap.add_argument("--log", help="append one line per run (JSON)")
    a = ap.parse_args(argv)
    scenes = list(SCENES) if a.scene == "all" else [a.scene]
    jobs = [(s, k, d, a.max_time) for s in scenes for k in range(a.first, a.first + a.runs) for d in (False, True)]
    rows = []
    with mp.get_context("spawn").Pool(a.jobs, maxtasksperchild=4) as pool:
        for r in pool.imap_unordered(one, jobs):
            rows.append(r)
            print(json.dumps(r), flush=True)
            if a.log:
                with open(a.log, "a") as f:
                    f.write(json.dumps(r) + "\n")
    print(f"\n{'scene':6} {'camera':7} {'runs':>4} {'arrived':>8} {'touched':>8} {'fell':>5} {'time s':>7}")
    for s in scenes:
        for d in (False, True):
            k = [r for r in rows if r["scene"] == s and r["depth"] == d]
            t = [r["time_s"] for r in k if r["success"]]
            print(f"{s:6} {'with' if d else 'without':7} {len(k):4} {sum(r['success'] for r in k):8} {sum(bool(r['collisions']) for r in k):8} "
                  f"{sum(r['fallen'] for r in k):5} {np.median(t) if t else float('nan'):7.1f}")


if __name__ == "__main__":
    main()
