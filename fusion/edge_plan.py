"""Only a grid experiment. Resolve names to separate stands, never publish commands."""

import argparse
import json
from pathlib import Path

import numpy as np

from planner import STEP, astar, clearance
from sitefusion.catalog import write_json
from sitefusion.data import read_json
from sitefusion.poi import lookup


def grid_from_points(points, map_id, bounds_mm, *, floor_m=0.0):
    """One flat floor with observed ground. Unknown cells and furniture stay blocked."""
    left, bottom, right, top = bounds_mm
    w, dx = divmod(right - left, STEP)
    h, dy = divmod(top - bottom, STEP)
    if dx or dy or min(w, h) <= 0:
        raise ValueError("地图长宽须为 50 毫米的正整数倍")
    xy = points[:, :2]
    mask = np.all((xy >= np.array([left, bottom]) / 1000) & (xy < np.array([right, top]) / 1000), axis=1)
    cells = np.floor((xy[mask].astype(float) * 1000 - [left, bottom]) / STEP).astype(int)
    pos = cells[:, 1] * w + cells[:, 0]
    z = points[mask, 2] - floor_m
    floor = np.bincount(pos[np.abs(z) <= 0.03], minlength=h * w) >= 3
    occupied = np.bincount(pos[(z > 0.03) & (z <= 1.9)], minlength=h * w) > 0
    return make_grid(map_id, [left, bottom], (floor & ~occupied).reshape(h, w), "measured")


def make_grid(map_id, origin_mm, ground, scenario):
    # Coordinates are bottom-left cell corners. A bit here is support, not a path.
    return dict(
        map_id=map_id,
        scenario=scenario,
        origin_mm=list(origin_mm),
        step_mm=STEP,
        role="offline_only",
        ground=["".join(map(str, row)) for row in np.asarray(ground, dtype=np.uint8)],
    )


def trial(poi, stands, grid, start_m, name, radius_mm):
    if not (poi["map_id"] == stands["map_id"] == grid["map_id"]):
        raise ValueError("语义地标、站位和栅格的底图版本不同")
    if grid["step_mm"] != STEP or radius_mm <= 0:
        raise ValueError("使用 50 mm 网格及正的假设半径")
    matches = lookup(poi["objects"], name)["matches"]
    out = dict(
        map_id=poi["map_id"],
        scenario=grid["scenario"],
        role="offline_only",
        query=name,
        matches=matches,
        radius_mm=radius_mm,
        start_m=list(start_m),
        navigation_goal=None,
        path_m=[],
        length_m=None,
    )
    if len(matches) != 1:
        return dict(out, status="ambiguous" if matches else "unknown")
    # The surface location is intentionally NEVER used as the destination.
    ident = matches[0]["id"]
    stand = stands["stand_m"].get(ident)
    if stand is None:
        return dict(out, status="missing_stand")
    offset = np.asarray(grid["origin_mm"])

    def cell(xy):
        return tuple(np.floor((np.asarray(xy) * 1000 - offset) / STEP).astype(int)[::-1].tolist())

    ground = np.array([list(line) for line in grid["ground"]]) == "1"
    distance = clearance(ground)
    a, b = cell(start_m), cell(stand)
    path = astar(distance, radius_mm, a, b)
    out["stand_m"] = stand
    if not path:
        return dict(out, status="no_path")
    xy = (offset + STEP * (np.array(path)[:, ::-1] + 0.5)) / 1000
    return dict(
        out,
        status="candidate" if len(path) > 1 else "same_cell",
        length_m=(len(path) - 1) * STEP / 1000,
        path_m=xy.tolist(),
        min_grid_margin_mm=float(min(distance[p] for p in path) - radius_mm),
    )


def main():
    p = argparse.ArgumentParser(description="本机栅格推演，无设备接口")
    ops = p.add_subparsers(dest="op", required=True)
    g = ops.add_parser("grid")
    g.add_argument("site", type=Path)
    g.add_argument("--bounds-mm", nargs=4, required=True, type=int)
    g.add_argument("--floor-m", type=float, required=True)
    t = ops.add_parser("plan")
    t.add_argument("poi")
    t.add_argument("stands")
    t.add_argument("grid")
    t.add_argument("--name", required=True)
    t.add_argument("--start-m", nargs=2, required=True, type=float)
    t.add_argument("--radius-mm", required=True, type=int)
    for op in (t, g):
        op.add_argument("--out", type=Path, required=True)
    args = p.parse_args()
    if args.op == "grid":
        site = read_json(args.site)
        points = np.load(args.site.parent / site["lidar"], mmap_mode="r")
        result = grid_from_points(points, site["map_id"], args.bounds_mm, floor_m=args.floor_m)
    else:
        result = trial(
            read_json(args.poi),
            read_json(args.stands),
            read_json(args.grid),
            args.start_m,
            args.name,
            args.radius_mm,
        )
        print(
            json.dumps(
                {k: result[k] for k in ("query", "scenario", "status", "length_m")}, ensure_ascii=False
            )
        )
    write_json(args.out, result)


if __name__ == "__main__":
    main()
