"""Success rate of the closed loop over many start poses. Simulation, lockstep, no real time involved.

    python -I -m realtime.benchmarks.closed_loop_batch office --runs 24 --jobs 3 [--camera forward] [--depth] [--out DIR]

Start poses are drawn at random from free space that is connected with the goal, so that doors are approached from
all directions, which a fixed start pose never tests.
"""
from __future__ import annotations

import argparse
import json
import multiprocessing as mp
import sys
from pathlib import Path

import numpy as np

from realtime.simulation.world import SCENES


def start_poses(scene: str, n: int, seed: int = 0, clearance: float = 0.6, cell: float = 0.1) -> list[tuple]:
    """Random poses with some room around them, connected with the goal by ground a robot fits through."""
    from scipy import ndimage

    w = SCENES[scene]()
    lo, hi = np.array([-12.0, -12.0]), np.array([22.0, 12.0])
    shape = np.ceil((hi - lo) / cell).astype(int)
    clear = np.array([[w.clearance(np.array([lo[0] + (i + 0.5) * cell, lo[1] + (j + 0.5) * cell, 0.0])) for i in range(shape[0])] for j in range(shape[1])])
    level = np.array([[abs(w.floor_height(lo[0] + (i + 0.5) * cell, lo[1] + (j + 0.5) * cell)) < 0.02 for i in range(shape[0])] for j in range(shape[1])])
    edge = ndimage.distance_transform_edt(level) * cell          # to the next drop
    label, _ = ndimage.label((clear > 0.36) & (edge > 0.36))

    def at(p):
        i, j = ((np.asarray(p[:2]) - lo) / cell).astype(int)
        return j, i

    home = label[at(w.start)]
    goal = at(w.goal)
    if home == 0 or (label[goal] and label[goal] != home):
        raise ValueError(f"start and goal of {scene} are not connected")
    inside = (label == home) & (clear > clearance) & (edge > clearance)
    people = [np.asarray(k.position()) for k in w.walkers]
    rng = np.random.default_rng(seed)
    js, is_ = np.nonzero(inside)
    out = []
    while len(out) < n:
        k = rng.integers(len(js))
        p = lo + (np.array([is_[k], js[k]]) + 0.5) * cell
        if any(np.linalg.norm(p - k) < 1.2 for k in people):
            continue
        if np.linalg.norm(p - np.asarray(w.goal[:2])) > 3.0 and np.abs(p - np.asarray(w.start[:2])).max() < 20:
            out.append((round(float(p[0]), 2), round(float(p[1]), 2), round(float(rng.uniform(-np.pi, np.pi)), 3)))
    return out


def one(job: tuple) -> dict:
    scene, seed, start, camera, depth, max_time, out = job
    from realtime.simulation.closed_loop import ClosedLoop, RunConfig

    world = SCENES[scene]()
    world.start = start
    sim = ClosedLoop(world, RunConfig(seed, max_time, camera=camera, depth=depth, progress=False))
    r = sim.run()
    keys = ("success", "mode", "time_s", "path_m", "goal_distance_m", "collisions", "fallen", "min_clearance_m", "min_pedestrian_gap_m")
    row = {"scene": scene, "seed": seed, "start": start, **{k: r[k] for k in keys}, "odometry_max_cm": r["odometry"].get("max_cm")}
    trace = np.array(sim.trace)
    still = (np.abs(trace[:, 7]) < 0.05) & (np.abs(trace[:, 8]) < 0.05) & (trace[:, 0] > 7.0)      # columns 7-9: executed command
    row["standing_s"] = round(float(still.sum() * 0.1), 1)
    if out:
        name = f"{scene}_{seed}"
        np.savez_compressed(Path(out, name + ".npz"), trace=trace, start=start)
    return row


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("scene", choices=sorted(SCENES))
    ap.add_argument("--runs", type=int, default=12)
    ap.add_argument("--first", type=int, default=0, help="number of the first run, to continue a series")
    ap.add_argument("--jobs", type=int, default=2)
    ap.add_argument("--camera", default="", choices=["", "forward", "factory"])
    ap.add_argument("--depth", action="store_true", help="depth camera that sees the floor in front of the feet")
    ap.add_argument("--max-time", type=float, default=90.0)
    ap.add_argument("--out")
    a = ap.parse_args(argv)
    if a.out:
        Path(a.out).mkdir(parents=True, exist_ok=True)
    poses = start_poses(a.scene, a.first + a.runs)[a.first:]
    jobs = [(a.scene, a.first + k, p, a.camera, a.depth, a.max_time, a.out) for k, p in enumerate(poses)]
    rows = []
    with mp.get_context("spawn").Pool(a.jobs, maxtasksperchild=4) as pool:
        for r in pool.imap_unordered(one, jobs):
            rows.append(r)
            print(json.dumps(r, ensure_ascii=False), flush=True)
    ok = [r for r in rows if r["success"]]
    t = np.array([r["time_s"] for r in ok]) if ok else np.zeros(1)
    gaps = [r["min_clearance_m"] for r in rows]
    print(json.dumps({"scene": a.scene, "runs": len(rows), "success": len(ok), "collision_runs": sum(bool(r["collisions"]) for r in rows), "fallen": sum(r["fallen"] for r in rows),
                      "time_s_p50_max": [round(float(np.median(t)), 1), round(float(t.max()), 1)], "min_clearance_m_min_p5_p50": [round(float(v), 3) for v in (min(gaps), *np.percentile(gaps, [5, 50]))],
                      "standing_s_max": max(r["standing_s"] for r in rows)}))
    sys.exit(0 if len(ok) == len(rows) else 1)


if __name__ == "__main__":
    main()
