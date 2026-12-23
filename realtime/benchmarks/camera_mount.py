"""How much of the map gets a colour, depending on where the camera looks. Lock-step simulation, one walk per mount.

    python -m realtime.benchmarks.camera_mount office --mount factory --mount 0:87 --mount 15:87 --jobs 2
"""
from __future__ import annotations

import argparse
import json
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from realtime.config import g1
from realtime.geometry import transform
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.sensors import SimCamera
from realtime.simulation.world import SCENES

BANDS = {"floor": (-0.1, 0.1), "0.1-1.0 m": (0.1, 1.0), "1.0-2.0 m": (1.0, 2.0), "above 2.0 m": (2.0, 5.0)}


def one(job: tuple) -> dict:
    scene, mount, size, seed = job
    sim = ClosedLoop(SCENES[scene](), RunConfig(seed, camera="forward", camera_size=size))
    if mount == "factory":
        cam = g1.factory_camera(*size)
    else:
        pitch, fov = (float(v) for v in mount.split(":"))
        cam = g1.forward_camera(*size, pitch_deg=pitch, hfov_deg=fov)
    sim.camera = SimCamera(cam, np.random.default_rng(seed + 3))
    report = sim.run()
    c = sim.core.color.extract()
    solid = c["hits"] >= 3
    z = transform(sim.T_true_map, c["xyz"][solid])[:, 2]
    seen = c["views"][solid] >= 1
    out = {"scene": scene, "mount": mount, "success": report["success"], "time_s": report["time_s"], "voxels": int(solid.sum()), "colored": round(float(seen.mean()), 3)}
    for name, (lo, hi) in BANDS.items():
        m = (z >= lo) & (z < hi)
        out[name] = [int(m.sum()), round(float(seen[m].mean()), 3) if m.any() else None]
    return out


def main(argv=None) -> None:
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0], formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("scene", choices=sorted(SCENES))
    p.add_argument("--mount", action="append", default=[], help="factory, or pitch below the horizon and horizontal field of view in degrees, as 15:87")
    p.add_argument("--size", type=int, nargs=2, default=(320, 240))
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--jobs", type=int, default=1)
    a = p.parse_args(argv)
    jobs = [(a.scene, m, tuple(a.size), a.seed) for m in a.mount or ["factory", "15:87"]]
    with ProcessPoolExecutor(a.jobs) as pool:
        for r in pool.map(one, jobs):
            print(json.dumps(r), flush=True)


if __name__ == "__main__":
    main()
