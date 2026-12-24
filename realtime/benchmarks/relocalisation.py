"""Is a robot recognised in a map that covers only a part of the building? Simulation, office scene.

    python -I -m realtime.benchmarks.relocalisation make WORK [--maps 4 --places 120 --seed 0]
    python -I -m realtime.benchmarks.relocalisation score WORK [--maps 4 --walks 120 --jobs 2]

`make` lets the robot walk through a part of the office from several starts and keeps the maps. Then it records two
seconds of scans at random places of the whole building, once as it is and once with two people close to the robot and
one more door closed. Many of these places are not in the maps, and there the only right answer is "I do not know".
Another `--seed` gives other maps, places, people and noise.

`score` answers two questions. How often does a single search give the right, a wrong or no pose, with and without the
check for contradictions? And what happens on a walk past up to four places, with the rules of `runtime/stored.py`?
A wrong answer there would join two maps that do not belong together, so the number that matters is zero of them.
"""
from __future__ import annotations

import argparse
import multiprocessing as mp
import time
from pathlib import Path

import numpy as np

from realtime import _core
from realtime.benchmarks.closed_loop_batch import start_poses
from realtime.config import g1
from realtime.geometry import inv, make, rot, rotation_angle, transform
from realtime.simulation.world import SCENES

DOORS = [(1.2, 1.0, 2.15, 1.0), (9.4, 1.0, 10.35, 1.0), (3.4, -1.1, 4.35, -1.1), (7.0, -1.1, 7.95, -1.1)]
SETS = {"places": "unchanged", "places_changed": "people, closed door"}


class _Still:
    def __init__(self, T):
        self.T = T

    def at(self, t):
        return np.repeat(self.T[None, :3, :3], len(t), 0), np.repeat(self.T[None, :3, 3], len(t), 0)


def _map(job) -> str:
    """The robot looks for a thing until it has found it, and its map is kept. How much it covers depends on the start."""
    from realtime.semantic_memory.depth import ViewConfig
    from realtime.simulation.closed_loop import ClosedLoop, RunConfig
    from realtime.simulation.detector import DetectorConfig, SimDetector

    k, start, noise, out = job
    w = SCENES["office"]()
    w.start = start or w.start
    sim = ClosedLoop(w, RunConfig(noise, 60.0, camera="forward", camera_size=(320, 240), find="extinguisher"),
                     detector=SimDetector(DetectorConfig(latency=(0.5, 0.05)), noise, ViewConfig(patch=16)))
    r = sim.run()
    sim.core.map.save(out / f"map{k}")
    np.savez(out / f"map{k}_truth.npz", T_world_map=sim.T_true_map)
    return f"map{k}: {r['path_m']} m, {len(sim.core.backend.keyframes)} keyframes"


def _scan(job):
    """Two seconds of a standing robot, as one filtered cloud in the IMU frame."""
    from realtime.simulation.sensors import Mid360

    i, T, changed = job                      # `i` also chooses the people, the door and the noise
    w, rng = SCENES["office"](), np.random.default_rng(9000 + i)
    if changed:
        n = 0
        for _ in range(200):
            a, r = rng.uniform(-np.pi, np.pi), rng.uniform(0.8, 3.0)
            x = T[:2, 3] + r * np.array([np.cos(a), np.sin(a)])
            if n < 2 and w.clearance(np.array([*x, 0.0])) > 0.3:
                w.cylinder(x[0], x[1], 0, 0.22, 1.7, label="someone")
                n += 1
        w.wall(*DOORS[rng.integers(4)])
    scene, _ = w.scene()
    lidar, X = Mid360(np.random.default_rng(1000 + i)), g1.T_IMU_LIDAR.astype(np.float32)
    parts = [lidar.scan(scene, _Still(T), 0.1 * (k + 1)).xyz @ X[:3, :3].T + X[:3, 3] for k in range(20)]
    return _core.voxel_filter(np.concatenate(parts).astype(np.float32), 0.12)


def make_data(a) -> None:
    a.work.mkdir(parents=True, exist_ok=True)
    other = 10000 * a.seed
    rng = np.random.default_rng(5 + other)
    T = [make(rot("z", yaw) @ rot("y", rng.normal(0, 0.03)) @ rot("x", rng.normal(0, 0.03)), [x, y, 0.79]) @ g1.T_BODY_IMU
         for x, y, yaw in start_poses("office", a.places, seed=77 + other, clearance=0.45)]
    starts = start_poses("office", a.maps, seed=11 + other)
    starts = starts if other else [None, *starts]        # None: where the robot stands in the scene
    with mp.get_context("spawn").Pool(a.jobs) as pool:
        for line in pool.imap(_map, [(k, starts[k], k + other, a.work) for k in range(a.maps)]):
            print(line, flush=True)
        for name in SETS:
            clouds = pool.map(_scan, [(i + other, t, name != "places") for i, t in enumerate(T)])
            np.savez_compressed(a.work / f"{name}.npz", T=np.array(T), n=[len(c) for c in clouds], cloud=np.concatenate(clouds))
            print(name, len(clouds), flush=True)


def _score(job) -> list[dict]:
    """All searches and walks for one map and one set of scans."""
    from realtime.mapping.consistency import ConsistencyCheck
    from realtime.runtime.stored import load_maps

    work, name, m, walks = job
    c = g1.core_config()
    s = load_maps(work / f"map{m}", c.color, c.backend)[1][0]
    T_world_map = np.load(work / f"map{m}_truth.npz")["T_world_map"]
    q = np.load(work / f"{name}.npz")
    ends, rng = np.cumsum(q["n"]), np.random.default_rng(m)
    clouds, T, scene = np.split(q["cloud"], ends[:-1]), q["T"], SCENES["office"]().scene()[0]
    P = T[:, :3, 3]

    def visible(p, r) -> bool:
        d = r - p
        n = np.linalg.norm(d)
        return n < 1e-6 or scene.cast(p[None].astype(np.float32), (d / n)[None].astype(np.float32), 50.0)[0][0] > n - 0.05

    def right(T_map_imu, i) -> bool:
        E = inv(inv(T_world_map) @ T[i]) @ T_map_imu
        return bool(np.linalg.norm(E[:3, 3]) < 0.3 and rotation_angle(E[:3, :3]) < 0.1)

    keyframes = [transform(T_world_map, k.T_map_imu[:3, 3][None])[0] for k in s.backend.keyframes]
    check, out = ConsistencyCheck(s.grid, s.color), []
    for i in range(min(walks, len(T))):
        D = make(rot("z", float(rng.uniform(-np.pi, np.pi))), [*rng.uniform(-5, 5, 2), 0.0])        # frame of the running odometry
        t0 = time.perf_counter()
        r = s.backend.relocalize(clouds[i], D @ T[i], check=check)
        ms = 1e3 * (time.perf_counter() - t0)
        plain = s.backend.relocalize(clouds[i], D @ T[i])
        row = {"set": name, "map": m, "place": i, "near": min((float(np.linalg.norm(k - P[i])) for k in keyframes if visible(P[i], k)), default=99.0), "ms": ms,
               "checked": None if not r.ok else right(r.T_map_imu, i), "plain": None if not plain.ok else right(plain.T_map_imu, i)}
        # On from there, always to a place in sight.
        way = [i]
        while len(way) < 4:
            d = np.linalg.norm(P - P[way[-1]], axis=1)
            n = [k for k in np.flatnonzero((d > 1.0) & (d < 3.0)) if k not in way and visible(P[way[-1]], P[k])]
            if not n:
                break
            way.append(int(rng.choice(n)))
        s.forget()
        answer, now = None, 0.0
        for k, i in enumerate(way):
            for _ in range(2):
                now += 1.0
                part = clouds[i][rng.random(len(clouds[i])) < 0.7]
                if answer is None and (T_map_run := s.look(now, part, D @ T[i])) is not None:
                    answer = right(T_map_run @ D @ T[i], i), k + 1
            now += 4.0
        out.append(row | {"way": len(way), "answer": answer, "near_way": min(min((float(np.linalg.norm(q - P[k])) for q in keyframes if visible(P[k], q)), default=99.0) for k in way)})
    return out


def score(a) -> None:
    import json

    jobs = [(a.work, name, m, a.walks) for name in SETS for m in range(a.maps)]
    with mp.get_context("spawn").Pool(a.jobs) as pool:
        rows = [r for part in pool.imap_unordered(_score, jobs) for r in part]
    (a.work / "score.json").write_text(json.dumps(rows))
    for name, text in SETS.items():
        rs = [r for r in rows if r["set"] == name]
        print(f"\n{text}: {len(rs)} places x maps, one search {np.median([r['ms'] for r in rs]):.0f} ms (median), {max(r['ms'] for r in rs):.0f} ms (longest)")
        print("  nearest keyframe in sight     n | without check: right wrong | with check: right wrong | walk from there: right wrong unknown, places needed")
        for lo, hi in ((0, 1), (1, 2), (2, 4), (4, 90), (90, 100)):
            b = [r for r in rs if lo <= r["near"] < hi]
            w = [r["answer"] for r in b]
            need = [v[1] for v in w if v]
            print(f"  {'none' if lo == 90 else f'{lo}-{hi} m':>22s} {len(b):7d} |" + "".join(f"{sum(r[k] is True for r in b):17d} {sum(r[k] is False for r in b):5d}      |" for k in ("plain", "checked")) +
                  f"{sum(bool(v and v[0]) for v in w):17d} {sum(bool(v and not v[0]) for v in w):5d} {sum(v is None for v in w):7d}, {np.mean(need) if need else 0:.1f}")
        lost = [r for r in rs if r["near_way"] > 90]
        print(f"  walks that never come into the mapped part: {len(lost)}, joined with the map: {sum(r['answer'] is not None for r in lost)}")


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("what", choices=["make", "score"])
    p.add_argument("work", type=Path)
    p.add_argument("--maps", type=int, default=4)
    p.add_argument("--places", type=int, default=120)
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--walks", type=int, default=120)
    p.add_argument("--jobs", type=int, default=2)
    a = p.parse_args()
    (make_data if a.what == "make" else score)(a)


if __name__ == "__main__":
    main()
