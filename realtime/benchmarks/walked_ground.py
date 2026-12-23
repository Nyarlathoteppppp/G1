"""False obstacles on real data: ground that the robot walks over a moment later cannot have been blocked.

    python -m realtime.benchmarks.walked_ground run.bag [--stop 60] [--set local.min_share=0.0]

The recording runs through the complete realtime core. For every scan the state of the local map is stored at
the places where the body will be during the next seconds. Whatever is called an obstacle there is false, apart
from people who have walked away in the meantime. Reported by distance ahead:

  blocked      an obstacle or a drop within 15 cm of the body centre: certainly wrong
  not_walkable clearance below what the global planner needs (its `inscribed` radius)
  unknown      nobody has seen the ground there yet: honest, but the planner has to go slowly

The bag must hold /livox/lidar and /livox/imu, as in HR2-KILO (public recordings of a walking G1).
"""
from __future__ import annotations

import argparse
import json

import numpy as np

from realtime.config import g1
from realtime.runtime.core import RealtimeCore
from realtime.sensors.bag import BagReplay

BINS = ((0.6, 1.0), (1.0, 1.5), (1.5, 2.0), (2.0, 3.0), (3.0, 4.5))


def set_option(cfg, item: str) -> None:
    """local.x=1 changes LocalMapConfig, anything else a dotted path of CoreConfig."""
    key, value = item.split("=", 1)
    names = key.replace("local.", "local_map.", 1).split(".")
    for n in names[:-1]:
        cfg = getattr(cfg, n)
    current = getattr(cfg, names[-1])
    setattr(cfg, names[-1], value.lower() == "true" if isinstance(current, bool) else type(current)(json.loads(value)))


def replay(bag: BagReplay, core: RealtimeCore, start: float, stop: float | None):
    """Yields the core after every registered scan."""
    imu_until, waiting = -np.inf, []
    for e in bag.events(("imu", "scan"), start, stop):
        if e.kind == "imu":
            core.on_imu(e.data[None])
            imu_until = e.data[0] - core.cfg.imu_delay
        else:
            waiting.append(e.data)
        while waiting and imu_until >= waiting[0].t_end:
            out = core.on_scan(waiting.pop(0))
            if out is not None and out.local is not None:
                yield out


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("bag")
    ap.add_argument("--start", type=float, default=0.0)
    ap.add_argument("--stop", type=float, default=None)
    ap.add_argument("--ahead", type=float, default=8.0, help="how far to look into the future [s]")
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE")
    a = ap.parse_args()
    cfg = g1.core_config()
    for item in a.set:
        set_option(cfg, item)
    core = RealtimeCore(cfg)
    maps, poses, ms, near = [], [], [], []
    for out in replay(BagReplay(a.bag), core, a.start, a.stop):
        p = (np.asarray(out.lio.T_world_imu) @ core.T_imu_body)[:2, 3]
        s, o, cell = core.local.state, np.asarray(core.local.grid_origin), core.local.config.cell
        c, r = np.floor((p - o) / cell).astype(int), int(5.0 / cell)
        lo = np.maximum(c - r, 0)
        cut = (slice(lo[1], c[1] + r + 1), slice(lo[0], c[0] + r + 1))
        maps.append((s[cut].copy(), core.local.esdf[cut].astype(np.float16), o + lo * cell))
        poses.append((out.t, *p))
        ms.append(out.local.ms_total)
        near.append(int((s[c[1] - r // 2:c[1] + r // 2, c[0] - r // 2:c[0] + r // 2] == 2).sum()))
    P = np.array(poses)
    inscribed = cfg.navigator.grid.inscribed
    rows = []
    for i, (s, d, o) in enumerate(maps):
        j = np.arange(i + 1, np.searchsorted(P[:, 0], P[i, 0] + a.ahead))
        if not len(j):
            continue
        q = np.floor((P[j, 1:] - o) / cell).astype(int)
        ok = ((q >= 0) & (q < np.array(s.shape)[::-1])).all(1)
        j, q = j[ok], q[ok]
        rows.append(np.column_stack([np.linalg.norm(P[j, 1:] - P[i, 1:], axis=1), s[q[:, 1], q[:, 0]], d[q[:, 1], q[:, 0]], np.full(len(j), i)]))
    R = np.concatenate(rows)
    table = {}
    for lo, hi in BINS:
        m = (R[:, 0] >= lo) & (R[:, 0] < hi)
        if m.sum() > 50:
            r = R[m]
            seen = r[:, 1] != 0
            table[f"{lo}-{hi} m"] = {"samples": int(m.sum()), "blocked_%": round(100 * float((seen & (r[:, 2] < 0.15)).mean()), 2),
                                     "not_walkable_%": round(100 * float((seen & (r[:, 2] < inscribed)).mean()), 2), "unknown_%": round(100 * float((~seen).mean()), 1),
                                     "scans_blocked_%": round(100 * len(np.unique(r[seen & (r[:, 2] < 0.15), 3])) / len(np.unique(r[:, 3])), 1)}
    path = float(np.linalg.norm(np.diff(P[:, 1:], axis=0), axis=1).sum())
    print(json.dumps({"bag": a.bag.split("/")[-1], "scans": len(P), "path_m": round(path, 1), "options": a.set, "ahead": table,
                      "obstacle_cells_within_2.5m": round(float(np.mean(near)), 1),
                      "local_map_ms_p50_p95": np.round(np.percentile(ms, [50, 95]), 1).tolist()}, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
